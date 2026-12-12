#include "openxr_runtime.hpp"
#include "osc.hpp"
#include "overlay.hpp"
#include "platform.hpp"
#include "recovery.hpp"
#include "telemetry.hpp"
#include "ui_server.hpp"
#include "vrchat_log.hpp"
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <openvr.h>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace fs = std::filesystem;
using namespace poya;
using Clock = std::chrono::steady_clock;

namespace {

volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
#ifdef _WIN32
BOOL WINAPI consoleCtrlHandler(DWORD ctrlType) {
    if (ctrlType == CTRL_C_EVENT || ctrlType == CTRL_BREAK_EVENT
        || ctrlType == CTRL_CLOSE_EVENT || ctrlType == CTRL_SHUTDOWN_EVENT) {
        running = 0;
        return TRUE;
    }
    return FALSE;
}
#endif

double number(const char* arg, double lo, double hi) {
    size_t end { };
    double n = std::stod(arg, &end);
    if (arg[end] || !(n >= lo && n <= hi))
        throw std::invalid_argument("Numeric setting out of range");
    return n;
}

uint16_t parsePort(const char* arg) {
    size_t end { };
    unsigned long p = std::stoul(arg, &end, 10);
    if (arg[0] == '\0' || arg[end] != '\0' || p > 65535)
        throw std::invalid_argument("Port must be in range 0..65535");
    return static_cast<uint16_t>(p);
}

RuntimeBackend parseBackendArg(std::string_view arg) {
    if (arg == "auto")
        return RuntimeBackend::Auto;
    if (arg == "openxr")
        return RuntimeBackend::OpenXr;
    if (arg == "openvr")
        return RuntimeBackend::OpenVr;
    throw std::invalid_argument("Backend must be auto, openxr, or openvr");
}

Vec col(const vr::HmdMatrix34_t& m, int c) { return { m.m[0][c], m.m[1][c], m.m[2][c] }; }
Vec transform(const vr::HmdMatrix34_t& m, Vec v) {
    return col(m, 3) + col(m, 0) * v.x + col(m, 1) * v.y + col(m, 2) * v.z;
}
Vec inverse(const vr::HmdMatrix34_t& m, Vec v) {
    Vec d = v - col(m, 3);
    return { dot(col(m, 0), d), dot(col(m, 1), d), dot(col(m, 2), d) };
}
bool validOriginMatrix(const vr::HmdMatrix34_t& m) {
    for (int c = 0; c < 4; ++c) {
        if (!finite(col(m, c)))
            return false;
    }
    const Vec x = col(m, 0), y = col(m, 1), z = col(m, 2);
    const double lx = length(x), ly = length(y), lz = length(z);
    return lx > 0.5 && lx < 1.5 && ly > 0.5 && ly < 1.5 && lz > 0.5 && lz < 1.5
        && dot(cross(x, y), z) > 0.5;
}
uint64_t openVrUniverse(vr::IVRSystem& sys) {
    return sys.GetUint64TrackedDeviceProperty(0, vr::Prop_CurrentUniverseId_Uint64);
}
bool openVrTracked(const vr::TrackedDevicePose_t& p) {
    return p.bDeviceIsConnected && p.bPoseIsValid
        && p.eTrackingResult == vr::TrackingResult_Running_OK;
}

class TrackerSession {
public:
    virtual ~TrackerSession() = default;
    virtual std::string backendId() const = 0;
    virtual std::string outputTarget() const = 0;
    virtual bool active() = 0;
    virtual bool checkSpaceReset() = 0;
    virtual void acceptSpaceReset() = 0;
    virtual std::optional<SpaceShift> takeSpaceShift() { return std::nullopt; }
    virtual void relocateFrame(Frame&, const SpaceShift&) const { }
    virtual uint64_t currentUniverse() const = 0;
    virtual RuntimeObservation sample(int handsMask, bool aligning, bool readTriggerHold,
                                      Clock::time_point now) = 0;
    virtual void refreshSessionAndOutput(const Settings& settings, bool& vrchatActive,
                                         bool& vrchatSessionReset) = 0;
    virtual Frame encodeFrame(const Skeleton& body, uint64_t uni) const = 0;
    virtual void applyFrameToBody(const Frame& f, Skeleton& body) const = 0;
    virtual bool publishOutput(const Frame& f, const Skeleton& body, const Settings& settings) = 0;
    virtual const char* connectedMessage() const = 0;
    virtual const char* waitingMessage() const = 0;
};

class OpenVrSession final : public TrackerSession {
public:
    OpenVrSession() {
        vr::EVRInitError err;
        sys_ = vr::VR_Init(&err, vr::VRApplication_Background);
        if (err != vr::VRInitError_None)
            throw std::runtime_error(vr::VR_GetVRInitErrorAsEnglishDescription(err));
        if (!client_.open()) {
            vr::VR_Shutdown();
            throw std::runtime_error("Cannot create tracker socket");
        }
        origin_ = sys_->GetRawZeroPoseToStandingAbsoluteTrackingPose();
        originValid_ = validOriginMatrix(origin_);
        universe_ = openVrUniverse(*sys_);
        pendingUniverse_ = universe_;
    }

    ~OpenVrSession() override {
        client_.close();
        vr::VR_Shutdown();
    }

    std::string backendId() const override { return "openvr_driver"; }
    std::string outputTarget() const override { return "SteamVR driver"; }

    bool active() override {
        hardSpaceReset_ = false;
        vr::VREvent_t ev;
        while (sys_->PollNextEvent(&ev, sizeof(ev))) {
            if (ev.eventType == vr::VREvent_Quit) {
                sys_->AcknowledgeQuit_Exiting();
                return false;
            }
            if ((ev.eventType == vr::VREvent_TrackedDeviceActivated
                 || ev.eventType == vr::VREvent_TrackedDeviceDeactivated)
                && ev.trackedDeviceIndex == vr::k_unTrackedDeviceIndex_Hmd)
                hardSpaceReset_ = true;
        }
        return running != 0;
    }

    bool checkSpaceReset() override {
        pendingUniverse_ = openVrUniverse(*sys_);
        return hardSpaceReset_ || pendingUniverse_ != universe_;
    }

    void acceptSpaceReset() override {
        universe_ = pendingUniverse_;
        origin_ = sys_->GetRawZeroPoseToStandingAbsoluteTrackingPose();
        originValid_ = validOriginMatrix(origin_);
        pendingShift_.reset();
        hardSpaceReset_ = false;
    }

    std::optional<SpaceShift> takeSpaceShift() override {
        auto out = pendingShift_;
        pendingShift_.reset();
        return out;
    }

    uint64_t currentUniverse() const override { return pendingUniverse_; }

    RuntimeObservation sample(int handsMask, bool aligning, bool readTriggerHold,
                              Clock::time_point) override {
        RuntimeObservation result { };
        vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount] { };
        const vr::HmdMatrix34_t curOrigin = sys_->GetRawZeroPoseToStandingAbsoluteTrackingPose();
        sys_->GetDeviceToAbsoluteTrackingPose(
            vr::TrackingUniverseStanding, 0, poses, vr::k_unMaxTrackedDeviceCount
        );
        if (validOriginMatrix(curOrigin)) {
            if (originValid_) {
                bool moved = false;
                for (int c = 0; c < 4; ++c)
                    moved |= length(col(origin_, c) - col(curOrigin, c)) > 1e-5;
                if (moved) {
                    Quat oldQ = orientation(col(origin_, 1), col(origin_, 2) * -1);
                    Quat newQ = orientation(col(curOrigin, 1), col(curOrigin, 2) * -1);
                    Quat r = normalize(multiply(newQ, conjugate(oldQ)));
                    Vec t = col(curOrigin, 3) - rotate(r, col(origin_, 3));
                    if (finite(t) && finite(r)) {
                        if (pendingShift_) {
                            pendingShift_->translation
                                = t + rotate(r, pendingShift_->translation);
                            pendingShift_->rotation
                                = normalize(multiply(r, pendingShift_->rotation));
                        } else {
                            pendingShift_ = SpaceShift { t, r };
                        }
                    }
                    origin_ = curOrigin;
                }
            } else {
                origin_ = curOrigin;
                originValid_ = true;
            }
        }
        result.connected = poses[0].bDeviceIsConnected;
        if (!openVrTracked(poses[0]))
            return result;
        auto& m = poses[0].mDeviceToAbsoluteTracking;
        auto& in = result.input;
        in = { col(m, 3), col(m, 0), col(m, 2) * -1, { } };
        if (!finite(in.head) || !finite(in.headRight) || !finite(in.forward))
            return result;
        result.valid = true;
        result.actionInputFocused = true;
        if (aligning)
            result.triggers.emplace();
        const uint64_t triggerMask = vr::ButtonMaskFromId(vr::k_EButton_SteamVR_Trigger);
        for (int i = 0; i < 2; ++i) {
            const bool needHandPose = aligning || (handsMask & (1 << i));
            const bool needController = needHandPose || readTriggerHold;
            if (!needController)
                continue;
            auto id = sys_->GetTrackedDeviceIndexForControllerRole(
                i ? vr::TrackedControllerRole_RightHand : vr::TrackedControllerRole_LeftHand
            );
            if (needHandPose && id < vr::k_unMaxTrackedDeviceCount && openVrTracked(poses[id])) {
                Vec p = col(poses[id].mDeviceToAbsoluteTracking, 3);
                if (finite(p))
                    in.hands[i] = p;
            }
            if (aligning || readTriggerHold) {
                vr::VRControllerState_t buttons { };
                const bool haveState = id < vr::k_unMaxTrackedDeviceCount
                    && poses[id].bDeviceIsConnected
                    && sys_->GetControllerState(id, &buttons, sizeof(buttons));
                if (haveState) {
                    ControllerTrigger& ct = result.triggerState[i];
                    ct.connected = true;
                    ct.touched = (buttons.ulButtonTouched & triggerMask) != 0;
                    ct.clicked = (buttons.ulButtonPressed & triggerMask) != 0;
                    float analog = 0.0f;
                    if (sys_->GetInt32TrackedDeviceProperty(id, vr::Prop_Axis1Type_Int32)
                        == vr::k_eControllerAxis_Trigger) {
                        analog = std::clamp(buttons.rAxis[1].x, 0.0f, 1.0f);
                    }
                    ct.value = ct.clicked ? 1.0f : analog;
                }
                if (result.triggers) {
                    if (!in.hands[i] || !haveState)
                        result.triggers.reset();
                    else
                        (*result.triggers)[i] = result.triggerState[i].value;
                }
            }
        }
        return result;
    }

    void refreshSessionAndOutput(const Settings&, bool& vrchatActive,
                                 bool& vrchatSessionReset) override {
        vrchatSessionReset = false;
        if (auto* apps = vr::VRApplications()) {
            uint32_t pid = apps->GetCurrentSceneProcessId();
            char appKeyBuf[vr::k_unMaxApplicationKeyLength] { };
            bool isVrc = pid != 0
                && apps->GetApplicationKeyByProcessId(pid, appKeyBuf, sizeof(appKeyBuf))
                    == vr::VRApplicationError_None
                && std::string_view(appKeyBuf) == "steam.app.438100";
            if ((vrchatActive_ && !isVrc) || (vrchatPid_ != 0 && isVrc && pid != vrchatPid_))
                vrchatSessionReset = true;
            vrchatActive_ = isVrc;
            vrchatPid_ = isVrc ? pid : 0;
        }
        vrchatActive = vrchatActive_;
    }

    Frame encodeFrame(const Skeleton& body, uint64_t uni) const override {
        Frame f { };
        f.universe = uni;
        Quat origQ = orientation(col(origin_, 1), col(origin_, 2) * -1);
        Quat invQ = conjugate(origQ);
        for (size_t i = 0; i < 5; ++i) {
            const auto& p = body.nodes[Waist + i];
            f.poses[i] = { inverse(origin_, p.p), multiply(invQ, p.q) };
        }
        return f;
    }

    void applyFrameToBody(const Frame& f, Skeleton& body) const override {
        Quat origQ = orientation(col(origin_, 1), col(origin_, 2) * -1);
        for (size_t i = 0; i < f.poses.size(); ++i) {
            body.nodes[Waist + i].p = transform(origin_, f.poses[i].p);
            body.nodes[Waist + i].q = multiply(origQ, f.poses[i].q);
        }
    }

    bool publishOutput(const Frame& f, const Skeleton&, const Settings&) override {
        return client_.sendFrame(endpoint_, f);
    }

    const char* connectedMessage() const override { return "SteamVR tracker driver connected\n"; }
    const char* waitingMessage() const override { return "Waiting for SteamVR tracker driver\n"; }

private:
    vr::IVRSystem* sys_ { nullptr };
    LocalDatagramClient client_;
    Endpoint endpoint_;
    vr::HmdMatrix34_t origin_ { };
    bool originValid_ { false };
    std::optional<SpaceShift> pendingShift_;
    uint64_t universe_ { 0 };
    uint64_t pendingUniverse_ { 0 };
    bool hardSpaceReset_ { false };
    uint32_t vrchatPid_ { 0 };
    bool vrchatActive_ { false };
};

#ifdef POYASIMU_HAVE_OPENXR
class OpenXrOscSession final : public TrackerSession {
public:
    explicit OpenXrOscSession(const Settings& settings) {
        oscSender_.configure(settings.oscHost, static_cast<uint16_t>(settings.oscPort));
        if (settings.oscRecvPort > 0)
            oscReceiver_.configure(static_cast<uint16_t>(settings.oscRecvPort));
    }

    std::string backendId() const override { return "openxr_osc"; }
    std::string outputTarget() const override { return oscSender_.targetLabel(); }
    const std::string& runtimeName() const { return xr_.runtimeName(); }
    const std::string& referenceSpaceName() const { return xr_.referenceSpaceName(); }

    bool active() override { return running != 0 && xr_.active(); }
    bool checkSpaceReset() override { return xr_.spaceChanged(); }
    void acceptSpaceReset() override { }
    std::optional<SpaceShift> takeSpaceShift() override { return xr_.takeSpaceShift(); }
    void relocateFrame(Frame& f, const SpaceShift& shift) const override {
        for (auto& p : f.poses) {
            p.p = shift.translation + rotate(shift.rotation, p.p);
            p.q = normalize(multiply(shift.rotation, p.q));
        }
    }
    uint64_t currentUniverse() const override { return 1; }

    RuntimeObservation sample(int handsMask, bool aligning, bool readTriggerHold,
                              Clock::time_point now) override {
        lastOscFallback_ = oscReceiver_.poll(now);
        return xr_.sample(handsMask, aligning, readTriggerHold, lastOscFallback_);
    }

    void refreshSessionAndOutput(const Settings& settings, bool& vrchatActive,
                                 bool& vrchatSessionReset) override {
        oscSender_.configure(settings.oscHost, static_cast<uint16_t>(settings.oscPort));
        oscReceiver_.configure(static_cast<uint16_t>(settings.oscRecvPort));
        bool nowActive = lastOscFallback_.vrchatOscSeen;
        vrchatSessionReset = (prevVrchatOscSeen_ && !nowActive);
        prevVrchatOscSeen_ = nowActive;
        vrchatActive = nowActive;
    }

    Frame encodeFrame(const Skeleton& body, uint64_t uni) const override {
        Frame f { };
        f.universe = uni;
        for (size_t i = 0; i < 5; ++i)
            f.poses[i] = body.nodes[Waist + i];
        return f;
    }

    void applyFrameToBody(const Frame& f, Skeleton& body) const override {
        for (size_t i = 0; i < 5; ++i)
            body.nodes[Waist + i] = f.poses[i];
    }

    bool publishOutput(const Frame& f, const Skeleton& body, const Settings& settings) override {
        if (!f.valid)
            return oscSender_.targetLabel() != "disabled";
        return oscSender_.sendTrackers(body, settings.oscSendHead);
    }

    const char* connectedMessage() const override { return "VRChat OSC tracker output active\n"; }
    const char* waitingMessage() const override { return "Waiting for VRChat OSC output\n"; }

private:
    OpenXrRuntime xr_;
    VrchatOscSender oscSender_;
    VrchatOscReceiver oscReceiver_;
    OscGestureFallback lastOscFallback_ { };
    bool prevVrchatOscSeen_ { false };
};
#endif

std::unique_ptr<TrackerSession> createTrackerSession(RuntimeBackend requested,
                                                     const Settings& settings) {
#ifdef POYASIMU_HAVE_OPENXR
    if (requested == RuntimeBackend::OpenXr) {
        auto s = std::make_unique<OpenXrOscSession>(settings);
        std::cerr << "OpenXR (Monado/WiVRn) + VRChat OSC で接続しました [" << s->runtimeName()
                  << ", space=" << s->referenceSpaceName() << ", osc=" << s->outputTarget()
                  << "]\n";
        return s;
    }
    if (requested == RuntimeBackend::Auto) {
        std::string openxrError;
        try {
            auto s = std::make_unique<OpenXrOscSession>(settings);
            std::cerr << "OpenXR (Monado/WiVRn) + VRChat OSC で接続しました [" << s->runtimeName()
                      << ", space=" << s->referenceSpaceName() << ", osc=" << s->outputTarget()
                      << "]\n";
            return s;
        } catch (const std::exception& e) {
            openxrError = e.what();
        }
        try {
            auto s = std::make_unique<OpenVrSession>();
            std::cerr << "OpenVR (SteamVR) バックエンドで接続しました。\n";
            return s;
        } catch (const std::exception& openvrErr) {
            throw std::runtime_error("XRランタイムに接続できませんでした。\n  OpenXR: " + openxrError
                                     + "\n  OpenVR: " + openvrErr.what());
        }
    }
#else
    if (requested == RuntimeBackend::OpenXr)
        throw std::runtime_error("OpenXR backend was not enabled in this build");
#endif
    auto s = std::make_unique<OpenVrSession>();
    std::cerr << "OpenVR (SteamVR) バックエンドで接続しました。\n";
    return s;
}

void alignmentPrompt() {
    std::cerr << "長座でVRChatのTポーズ較正を済ませ、トリガーを一度離してください。"
                 "両手を足側へ伸ばして左右のトリガーを握ると、位置と向きが決まります。\n";
}

struct RunOptions {
    std::optional<std::string> recordPath;
    std::optional<RuntimeBackend> backendOverride;
    bool enableUi { false };
    std::string host { "127.0.0.1" };
    uint16_t port { 8765 };
    fs::path uiDir;
    bool openBrowser { false };
};

struct UiThreadGuard {
    UiServer* server { nullptr };
    std::atomic<bool> stopFlag { false };
    std::thread thread;

    void start(UiServer& s, bool openBrowser) {
        server = &s;
        server->start();
        std::cerr << "デスクトップモニター UI: " << server->url() << '\n';
        if (openBrowser)
            openUrlInBrowser(server->url());
        thread = std::thread([this] { server->runLoop(stopFlag); });
    }

    ~UiThreadGuard() {
        if (server) {
            stopFlag.store(true, std::memory_order_relaxed);
            server->stop();
        }
        if (thread.joinable())
            thread.join();
    }
};

void run(const RunOptions& opts) {
    Settings settings = loadSettings();
    fs::create_directories(configDir());
    ProcessLock lock(configDir() / "run.lock");

    const RuntimeBackend backendChoice = opts.backendOverride.value_or(settings.runtimeBackend);
    auto session = createTrackerSession(backendChoice, settings);

    std::optional<Solver> solver;
    SeatedAlignment gesture;
    bool connected = false;
    SkeletonOverlay overlay;
    uint64_t overlayReference = 0;

    TelemetryServer telemetry;
    ControlServer controlServer;
    TriggerCalibrationController triggerCal;
    triggerCal.setTemplate(loadCalibrationPoseTemplate());
    VrchatLogWatcher vrchatLog;
    std::optional<UiServer> uiServer;
    UiThreadGuard uiGuard;
    if (opts.enableUi) {
        uiServer.emplace(UiServerOptions {
            opts.host, opts.port, configDir(), opts.uiDir, defaultTelemetryEndpoint(),
            defaultControlEndpoint() });
        uiGuard.start(*uiServer, opts.openBrowser);
    }

    bool upright = settings.mode == TrackMode::Standing;
    bool autoCalHold = false;
    std::chrono::steady_clock::time_point autoCalHoldUntil { };
    std::optional<Bed> pendingBed;
    std::chrono::steady_clock::time_point pendingBedCommitAt { };
    bool wasLost = false, haveLast = false, warnedSettings = false;
    bool haveLastValidPose = false;
    Input lastValidInput { };
    Skeleton lastValidBody { };
    TriggerPair lastTriggerState { };
    bool vrchatActive = false;
    std::optional<bool> driverReady;
    Recovery recovery;
    Frame last { };
    std::ofstream log;
    if (opts.recordPath) {
        if (fs::exists(*opts.recordPath))
            throw std::runtime_error("Use a new CSV filename");
        log.open(*opts.recordPath);
        log.exceptions(std::ios::badbit | std::ios::failbit);
        log << "elapsed_s,samples,lost_head,missing_left,missing_right,unsent,waist_x,waist_y,"
               "waist_z,left_foot_x,left_foot_y,left_foot_z,right_foot_x,right_foot_y,right_foot_z,"
               "max_waist_step_m,max_knee_step_m,max_foot_step_m\n";
    }

    auto previous = Clock::now(), deadline = previous, settingsAt = previous, logAt = previous,
         start = previous, reportAt = start + std::chrono::seconds(1);
    unsigned samples = 0, lost = 0, leftMissing = 0, rightMissing = 0, unsent = 0;
    uint64_t totalSamples = 0, totalLost = 0, totalLeftMissing = 0, totalRightMissing = 0,
             totalUnsent = 0;
    std::array<double, 3> maxStep { }, liveMaxStep { };
    double smoothedHz = 60.0;

    alignmentPrompt();
    while (session->active()) {
        auto now = Clock::now();
        double dt = std::chrono::duration<double>(now - previous).count();
        previous = now;
        if (dt > 1e-4 && dt < 0.25)
            smoothedHz = smoothedHz * 0.9 + (1.0 / dt) * 0.1;

        bool reset = session->checkSpaceReset();
        bool enteringCalibration = false;
        bool vrchatSessionReset = false;

        if (now >= settingsAt) {
            settingsAt = now + std::chrono::milliseconds(250);
            try {
                Settings nextSettings = loadSettings();
                warnedSettings = false;
                reset |= nextSettings.bodySize() != settings.bodySize();
                bool newUpright = nextSettings.mode == TrackMode::Standing;
                if (newUpright != upright) {
                    wasLost = true;
                    enteringCalibration = newUpright;
                    if (!newUpright)
                        ++overlayReference;
                }
                upright = newUpright;
                settings = nextSettings;
                if (solver) {
                    solver->setCurl(settings.curl);
                    solver->setRollFollowAngle(settings.rollMode == RollMode::Angle);
                    solver->setFlexibleSpine(settings.spineModel == SpineModel::Flex);
                }
            } catch (const std::exception& e) {
                if (!warnedSettings) {
                    std::cerr << "Warning: failed to reload settings: " << e.what() << '\n';
                    warnedSettings = true;
                }
            }
            session->refreshSessionAndOutput(settings, vrchatActive, vrchatSessionReset);
        }

        const int hands = settings.handsMask();
        auto observation = session->sample(hands, reset || !solver || upright || autoCalHold,
                                           settings.calTriggerEnabled, now);
        if (auto shift = session->takeSpaceShift()) {
            if (solver)
                solver->relocateSpace(shift->translation, shift->rotation);
            if (pendingBed) {
                pendingBed->pillow
                    = shift->translation + rotate(shift->rotation, pendingBed->pillow);
                pendingBed->toe = shift->translation + rotate(shift->rotation, pendingBed->toe);
                pendingBed->toe.y = pendingBed->pillow.y;
            }
            if (haveLast)
                session->relocateFrame(last, *shift);
        }
        lastTriggerState = observation.triggerState;
        reset |= connected && !observation.connected;
        connected = observation.connected;
        if (reset || enteringCalibration) {
            if (solver)
                alignmentPrompt();
            if (reset)
                solver.reset();
            autoCalHold = false;
            pendingBed.reset();
            triggerCal.cancel(now, reset ? "space_reset" : "entering_standing");
            gesture = { };
            recovery = { };
            last = { };
            haveLast = false;
            ++overlayReference;
            session->acceptSpaceReset();
        }

        bool autoCalJustEnded = false;
        if (autoCalHold && (now >= autoCalHoldUntil || !settings.calTriggerEnabled
                            || !settings.calAutoArmVrchatLog || !observation.valid
                            || vrchatSessionReset || !solver || upright)) {
            autoCalHold = false;
            pendingBed.reset();
            autoCalJustEnded = true;
            std::cerr << "VRChat較正Tポーズの自動保持を終了しました。\n";
        }

        auto commitPendingBed = [&] {
            if (!pendingBed)
                return;
            solver.emplace(*pendingBed);
            solver->setRollFollowAngle(settings.rollMode == RollMode::Angle);
            solver->setFlexibleSpine(settings.spineModel == SpineModel::Flex);
            pendingBed.reset();
            if (upright) {
                settings.mode = TrackMode::Tracking;
                saveSettings(settings);
                upright = false;
            }
            if (autoCalHold)
                autoCalHold = false;
            autoCalJustEnded = true;
            if (haveLast)
                recovery.resume(last);
            else
                wasLost = true;
            ++overlayReference;
            std::cerr << "VRChat較正と同時にベッド位置・向きを登録しました。寝姿勢の追跡を開始します。\n";
        };

        if (now >= logAt && settings.calTriggerEnabled && settings.calAutoArmVrchatLog) {
            logAt = now + std::chrono::milliseconds(100);
            auto logRes = vrchatLog.poll(settings.vrchatLogDir, now);
            if (logRes.event == VrchatLogEventKind::CalibrationPreparing) {
                if (solver && !upright) {
                    autoCalHold = true;
                    autoCalHoldUntil = now
                        + std::chrono::milliseconds(
                            static_cast<int64_t>(std::max(15.0, settings.calArmTimeoutS) * 1000.0));
                    pendingBed.reset();
                    gesture = { };
                    std::cerr << "VRChatのCalibrate FBTを検知しました。Tポーズを自動保持します（腕を前に伸ばして両トリガーでベッド位置も同時登録できます）。\n";
                }
            } else if (logRes.event == VrchatLogEventKind::CalibrationCompleted) {
                if (pendingBed) {
                    commitPendingBed();
                } else if (autoCalHold) {
                    autoCalHold = false;
                    autoCalJustEnded = true;
                    std::cerr << "VRChatの較正完了を検知しました。寝姿勢トラッキングへ滑らかに復帰します。\n";
                }
                if (triggerCal.state() == CalHoldState::Armed)
                    triggerCal.cancel(now, "vrchat_calibrated");
            } else if (logRes.event == VrchatLogEventKind::CalibrationSampling) {
                std::cerr << "VRChat較正サンプリングログを観測しました。\n";
            }
        }
        if (pendingBed && now >= pendingBedCommitAt)
            commitPendingBed();

        controlServer.poll([&](const JsonValue& req) {
            JsonValue resp = JsonValue::object();
            if (!req.isObject() || !req.find("action") || !req.find("action")->isString()) {
                resp.set("ok", JsonValue(false));
                resp.set("error", JsonValue("Missing calibration action"));
                return resp;
            }
            const auto& action = req.find("action")->asString();
            if (action == "arm") {
                bool armed = triggerCal.arm(now, "manual", lastTriggerState, settings);
                resp.set("ok", JsonValue(armed));
                if (!armed)
                    resp.set("error", JsonValue("Cannot arm while disabled or already holding"));
            } else if (action == "cancel") {
                bool wasHolding = triggerCal.isHolding() || autoCalHold;
                autoCalHold = false;
                pendingBed.reset();
                triggerCal.cancel(now, "cancelled_manual");
                if (wasHolding && haveLast)
                    recovery.resume(last);
                resp.set("ok", JsonValue(true));
            } else if (action == "capture_pose") {
                if (!haveLastValidPose) {
                    resp.set("ok", JsonValue(false));
                    resp.set("error", JsonValue("No valid tracked pose to capture"));
                } else {
                    auto tpl = captureCalibrationPoseTemplate(lastValidInput, lastValidBody);
                    saveCalibrationPoseTemplate(tpl, configDir());
                    triggerCal.setTemplate(tpl);
                    std::cerr << "較正姿勢テンプレートを保存しました。\n";
                    resp.set("ok", JsonValue(true));
                }
            } else if (action == "clear_pose") {
                deleteCalibrationPoseTemplate(configDir());
                triggerCal.setTemplate(std::nullopt);
                std::cerr << "較正姿勢テンプレートを削除しました。\n";
                resp.set("ok", JsonValue(true));
            } else {
                resp.set("ok", JsonValue(false));
                resp.set("error", JsonValue("Unknown control action: " + action));
            }
            resp.set("calibration", triggerCalStatusToJson(triggerCal.status()));
            return resp;
        }, now);

        auto calRes = triggerCal.update(TriggerCalibrationController::UpdateContext {
            now,
            settings,
            observation.triggerState,
            observation.valid,
            driverReady.value_or(true),
            solver.has_value() && !upright,
            vrchatSessionReset,
            vrchatActive || !vrchatLog.activeFile().empty(),
            vrchatLog.activeFile(),
            vrchatLog.lastEventSummary(),
        });
        if (calRes.transitionLog)
            std::cerr << *calRes.transitionLog << '\n';

        auto& in = observation.input;
        Skeleton body { };
        Vec forward = horizontalForward(in);
        Frame f { };
        f.universe = session->currentUniverse();

        if (observation.valid) {
            if (!solver || upright || autoCalHold) {
                if (auto bed = gesture.capture(in, observation.triggers, settings.bodySize(),
                                               settings.curl)) {
                    // Hold calibration T-pose briefly so VRChat finishes reading it on the same trigger pull,
                    // then commit the newly captured bed and smoothly transition to tracking.
                    pendingBed = *bed;
                    pendingBedCommitAt = now + std::chrono::milliseconds(650);
                    std::cerr << "腕を前に伸ばした較正を検知しました。VRChat較正の確定に合わせてベッド位置・向きを同時登録します。\n";
                }
            }
            // Calibration can see both controllers even when they are disabled for tracking.
            for (int i = 0; i < 2; ++i)
                if (!(hands & (1 << i)))
                    in.hands[i].reset();
            if (wasLost) {
                if (solver)
                    solver->interrupt();
                recovery.resume(last);
            }
            wasLost = false;
            if (solver && !upright) {
                body = solver->step(in, dt);
                forward = solver->bedDirection();
            } else {
                body = calibrationPose(in, settings.heightM);
            }
            const bool holdActive = calRes.holdActive || (autoCalHold && solver && !upright);
            if ((calRes.justEnded || autoCalJustEnded) && !holdActive && haveLast)
                recovery.resume(last);
            if (holdActive && solver && !upright) {
                if (auto calPose = triggerCal.evaluateCalibrationPose(in, settings)) {
                    body = *calPose;
                    forward = horizontalForward(in);
                }
            }
            f = session->encodeFrame(body, session->currentUniverse());
            if (!holdActive)
                recovery.apply(f, dt);
            session->applyFrameToBody(f, body);
            lastValidInput = in;
            lastValidBody = body;
            haveLastValidPose = true;
            if (haveLast) {
                for (size_t i = 0; i < 5; ++i) {
                    size_t group = i == 0 ? 0 : i <= 2 ? 1 : 2;
                    double stepDist = length(f.poses[i].p - last.poses[i].p);
                    liveMaxStep[group] = std::max(liveMaxStep[group], stepDist);
                    if (opts.recordPath)
                        maxStep[group] = std::max(maxStep[group], stepDist);
                }
            }
            f.valid = 1;
            last = f;
            haveLast = true;
        } else {
            gesture = { };
            wasLost = true;
        }

        f.sampleNs = monotonicNs();
        bool sent = session->publishOutput(f, body, settings);
        if (!driverReady || sent != *driverReady) {
            std::cerr << (sent ? session->connectedMessage() : session->waitingMessage());
        }
        driverReady = sent;
        overlay.update(f.valid ? &body : nullptr, forward, overlayReference, now);

        ++totalSamples;
        totalLost += !f.valid;
        totalUnsent += !sent;
        totalLeftMissing += (hands & 1) && !in.hands[0];
        totalRightMissing += (hands & 2) && !in.hands[1];

        telemetry.publish([&] {
            TelemetrySnapshot snap;
            snap.source = "live";
            snap.backend = session->backendId();
            snap.outputTarget = session->outputTarget();
            snap.timestampMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::system_clock::now().time_since_epoch())
                                   .count();
            snap.uptimeS = std::chrono::duration<double>(now - start).count();
            snap.hz = smoothedHz;
            snap.runtimeConnected = true;
            snap.hmdConnected = observation.connected;
            snap.hmdValid = f.valid != 0;
            snap.driverConnected = sent;
            snap.aligned = solver.has_value();
            snap.mode = upright ? "standing" : (solver ? "tracking" : "waiting_alignment");
            if (solver && !upright)
                snap.solver = solver->diagnostics();
            snap.calibration = triggerCal.status();
            const bool holdActiveSnap = calRes.holdActive || (autoCalHold && solver && !upright);
            if (autoCalHold && solver && !upright) {
                snap.calibration.state = CalHoldState::Holding;
                snap.calibration.holdOutputActive = true;
                snap.calibration.armReason = "vrchat_log_auto";
                snap.calibration.holdRemainingS = std::max(
                    0.0, std::chrono::duration<double>(autoCalHoldUntil - now).count());
            }
            snap.posture = classifyPosture(f.valid != 0, upright || !solver, snap.solver,
                                           holdActiveSnap);
            snap.recoveryActive = recovery.active();
            snap.recoveryProgress = recovery.progressValue();
            snap.universe = f.universe;
            snap.overlayReference = overlayReference;
            snap.handsMask = hands;
            snap.samples = totalSamples;
            snap.lostHead = totalLost;
            snap.missingLeft = totalLeftMissing;
            snap.missingRight = totalRightMissing;
            snap.unsent = totalUnsent;
            snap.maxStepM = liveMaxStep;
            snap.hasInput = observation.valid;
            snap.input = in;
            snap.triggers = observation.triggers;
            if (solver) {
                snap.bed = solver->bedInfo();
                snap.footward = solver->bedDirection();
                snap.left = solver->diagnostics().left;
                snap.floorY = solver->diagnostics().floorY;
            }
            snap.hasSkeleton = f.valid != 0;
            snap.skeleton = body;
            snap.skeletonForward = forward;
            snap.settings = settings;
            return snapshotToJsonLine(snap);
        }, now);

        if (opts.recordPath) {
            ++samples;
            lost += !f.valid;
            unsent += !sent;
            leftMissing += (hands & 1) && !in.hands[0];
            rightMissing += (hands & 2) && !in.hands[1];
            if (now >= reportAt) {
                log << std::chrono::duration<double>(now - start).count() << ',' << samples << ','
                    << lost << ',' << leftMissing << ',' << rightMissing << ',' << unsent;
                for (size_t i : { 0, 3, 4 }) {
                    const auto& p = last.poses[i].p;
                    if (haveLast)
                        log << ',' << p.x << ',' << p.y << ',' << p.z;
                    else
                        log << ",,,";
                }
                for (double d : maxStep)
                    log << ',' << d;
                log << '\n' << std::flush;
                samples = lost = leftMissing = rightMissing = unsent = 0;
                maxStep = { };
                reportAt = now + std::chrono::seconds(1);
            }
        }

        deadline += std::chrono::nanoseconds(16'666'667);
        if (deadline < now)
            deadline = now;
        std::this_thread::sleep_until(deadline);
    }
}

void runUiCommand(const RunOptions& opts) {
    UiServer server(UiServerOptions {
        opts.host, opts.port, configDir(), opts.uiDir, defaultTelemetryEndpoint(),
        defaultControlEndpoint() });
    server.start();
    std::cout << "Desktop UI listening at " << server.url() << '\n' << std::flush;
    if (opts.openBrowser)
        openUrlInBrowser(server.url());

    std::atomic<bool> stopFlag { false };
    std::thread uiThread([&] { server.runLoop(stopFlag); });
    while (running)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    stopFlag.store(true, std::memory_order_relaxed);
    server.stop();
    if (uiThread.joinable())
        uiThread.join();
}

int runStatusCommand(bool asJson) {
    auto line = fetchTelemetryOnce(defaultTelemetryEndpoint(), 500);
    if (!line) {
        if (asJson)
            std::cout << "{\"running\":false}\n";
        else
            std::cout << "poyasimu-track is not running\n";
        return 1;
    }

    JsonValue snap = parseJson(*line);
    if (asJson) {
        if (snap.isObject())
            snap.set("running", JsonValue(true));
        std::cout << dumpJson(snap, true) << '\n';
        return 0;
    }

    auto str = [&](const char* k, const char* def = "-") -> std::string {
        const auto* v = snap.find(k);
        return (v && v->isString()) ? v->asString() : std::string(def);
    };
    auto flag = [&](const char* k) -> bool {
        const auto* v = snap.find(k);
        return v && v->isBool() && v->asBool();
    };
    auto num = [&](const char* k) -> double {
        const auto* v = snap.find(k);
        return (v && v->isNumber()) ? v->asNumber() : 0.0;
    };

    std::cout << "Status: running (" << std::fixed << std::setprecision(1) << num("hz") << " Hz, uptime "
              << num("uptime_s") << "s)\n"
              << "  Backend / Output: " << str("backend") << " (" << str("output_target") << ")\n"
              << "  Mode / Posture: " << str("mode") << " / " << str("posture") << '\n'
              << "  HMD: " << (flag("hmd_valid") ? "tracked" : (flag("hmd_connected") ? "connected/invalid" : "disconnected"))
              << " | Output: " << (flag("driver_connected") ? "connected" : "waiting")
              << " | Aligned: " << (flag("aligned") ? "yes" : "no") << '\n';
    if (flag("recovery_active")) {
        std::cout << "  Recovery: active (" << std::setprecision(0)
                  << num("recovery_progress") * 100.0 << "%)\n";
    }
    if (const auto* sol = snap.find("solver"); sol && sol->isObject()) {
        auto snum = [&](const char* k) {
            const auto* v = sol->find(k);
            return (v && v->isNumber()) ? v->asNumber() : 0.0;
        };
        std::cout << std::setprecision(3)
                  << "  Solver: h=" << snum("normalized_h")
                  << " angle=" << std::setprecision(1) << snum("head_angle_deg") << "deg"
                  << " side=" << static_cast<int>(snum("side"))
                  << " sit=" << std::setprecision(2) << snum("sit")
                  << " evidence=" << std::setprecision(3) << snum("evidence") << "s\n";
    }
    if (const auto* cal = snap.find("calibration"); cal && cal->isObject()) {
        auto cstr = [&](const char* k) -> std::string {
            const auto* v = cal->find(k);
            return (v && v->isString()) ? v->asString() : std::string("-");
        };
        auto cflag = [&](const char* k) {
            const auto* v = cal->find(k);
            return v && v->isBool() && v->asBool();
        };
        std::cout << "  TriggerCal: state=" << cstr("state")
                  << " template=" << (cflag("template_loaded") ? "saved" : "none")
                  << " vrchat=" << (cflag("vrchat_active") ? "active" : "inactive") << '\n';
    }
    if (const auto* st = snap.find("settings"); st && st->isObject()) {
        std::cout << "  Settings: " << dumpJson(*st) << '\n';
    }
    return 0;
}

int runSettingsCommand(int argc, char** argv) {
    if (argc == 2) {
        Settings s = loadSettings();
        std::cout << "Config: " << settingsFilePath().string() << '\n';
        for (const auto& spec : settingSpecs()) {
            std::cout << "  " << std::left << std::setw(24) << spec.key << " = "
                      << std::setw(12) << formatSettingValue(s, spec)
                      << " (" << (spec.effect == SettingEffect::Live ? "live" : "recalibrate")
                      << ")  # " << spec.label << '\n';
        }
        return 0;
    }
    std::string_view sub = argv[2];
    if (sub == "get" && argc == 4) {
        const auto* spec = findSettingSpec(argv[3]);
        if (!spec)
            throw std::invalid_argument(std::string("Unknown setting key: ") + argv[3]);
        Settings s = loadSettings();
        std::cout << formatSettingValue(s, *spec) << '\n';
        return 0;
    }
    if (sub == "set" && argc == 5) {
        Settings next = applySettingString(loadSettings(), argv[3], argv[4]);
        saveSettings(next);
        const auto* spec = findSettingSpec(argv[3]);
        std::cout << argv[3] << " = " << formatSettingValue(next, *spec) << '\n';
        return 0;
    }
    if (sub == "reset" && (argc == 3 || argc == 4)) {
        std::optional<std::string_view> key;
        if (argc == 4)
            key = argv[3];
        Settings next = resetSetting(loadSettings(), key);
        saveSettings(next);
        if (key)
            std::cout << "Reset setting '" << *key << "' to default.\n";
        else
            std::cout << "Reset all settings to defaults.\n";
        return 0;
    }
    throw std::invalid_argument(
        "Usage: poyasimu-track settings | settings get KEY | settings set KEY VALUE | settings reset [KEY]");
}

RunOptions parseServerArgs(int argc, char** argv, int startIdx, bool allowRunOpts) {
    RunOptions opts;
    for (int i = startIdx; i < argc; ++i) {
        std::string_view arg = argv[i];
        auto needNext = [&](const char* flag) -> const char* {
            if (i + 1 >= argc)
                throw std::invalid_argument(std::string("Missing value for ") + flag);
            return argv[++i];
        };
        if (allowRunOpts && arg == "--record") {
            opts.recordPath = needNext("--record");
        } else if (allowRunOpts && arg == "--backend") {
            opts.backendOverride = parseBackendArg(needNext("--backend"));
        } else if (allowRunOpts && arg == "--ui") {
            opts.enableUi = true;
        } else if (arg == "--port") {
            opts.port = parsePort(needNext("--port"));
        } else if (arg == "--host") {
            opts.host = needNext("--host");
        } else if (arg == "--ui-dir") {
            opts.uiDir = needNext("--ui-dir");
        } else if (arg == "--open") {
            opts.openBrowser = true;
        } else {
            throw std::invalid_argument(std::string("Unknown option: ") + std::string(arg));
        }
    }
    return opts;
}

int runCalibrationCommand(int argc, char** argv) {
    if (argc != 3) {
        throw std::invalid_argument(
            "Usage: poyasimu-track cal arm | cancel | save-pose | clear-pose");
    }
    std::string_view sub = argv[2];
    std::string action;
    if (sub == "arm")
        action = "arm";
    else if (sub == "cancel")
        action = "cancel";
    else if (sub == "save-pose")
        action = "capture_pose";
    else if (sub == "clear-pose")
        action = "clear_pose";
    else
        throw std::invalid_argument(
            "Usage: poyasimu-track cal arm | cancel | save-pose | clear-pose");

    JsonValue req = JsonValue::object();
    req.set("action", JsonValue(action));
    auto resp = sendControlRequest(req, defaultControlEndpoint(), 500);
    if (!resp) {
        if (action == "clear_pose") {
            bool removed = deleteCalibrationPoseTemplate(configDir());
            std::cout << (removed ? "Removed saved calibration pose template.\n"
                                  : "No saved calibration pose template found.\n");
            return 0;
        }
        std::cerr << "poyasimu-track run is not running\n";
        return 1;
    }

    const bool ok = resp->find("ok") && resp->find("ok")->isBool() && resp->find("ok")->asBool();
    if (!ok) {
        const auto* err = resp->find("error");
        std::cerr << (err && err->isString() ? err->asString() : "Calibration action failed") << '\n';
        return 1;
    }
    std::cout << "Calibration action '" << sub << "' succeeded.\n";
    return 0;
}

void printUsage() {
    std::cout << "poyasimu-track run [--backend auto|openxr|openvr] [--record FILE.csv] [--ui] [--port PORT] [--host ADDR] [--ui-dir DIR] [--open]\n"
                 "poyasimu-track ui [--port PORT] [--host ADDR] [--ui-dir DIR] [--open]\n"
                 "poyasimu-track status [--json]\n"
                 "poyasimu-track cal arm | cancel | save-pose | clear-pose\n"
                 "poyasimu-track settings [get KEY | set KEY VALUE | reset [KEY]]\n"
                 "poyasimu-track calibrate HEIGHT_METRES [SEATED_HMD_METRES]\n"
                 "poyasimu-track curl 0..1 | hands on|off|left|right | standing | tracking\n";
}

}

int main(int argc, char** argv) {
    enableUtf8Console();
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
#ifdef _WIN32
    SetConsoleCtrlHandler(consoleCtrlHandler, TRUE);
#else
    std::signal(SIGPIPE, SIG_IGN);
#endif
    try {
        std::string cmd = argc > 1 ? argv[1] : "run";
        if (cmd == "run") {
            run(parseServerArgs(argc, argv, 2, true));
        } else if (cmd == "ui") {
            runUiCommand(parseServerArgs(argc, argv, 2, false));
        } else if (cmd == "status" && (argc == 2 || (argc == 3 && std::string_view(argv[2]) == "--json"))) {
            return runStatusCommand(argc == 3);
        } else if (cmd == "cal") {
            return runCalibrationCommand(argc, argv);
        } else if (cmd == "settings") {
            return runSettingsCommand(argc, argv);
        } else if (cmd == "calibrate" && (argc == 3 || argc == 4)) {
            double height = number(argv[2], 0.7, 2.6);
            double seated = argc == 4 ? number(argv[3], 0.2, height) : estimatedSeatedHeight(height);
            Settings s = loadSettings();
            s.heightM = height;
            s.seatedEyeHeightM = seated;
            saveSettings(s);
            std::cout << "Saved body dimensions. Start run and align while sitting with legs extended.\n";
        } else if (cmd == "curl" && argc == 3) {
            Settings s = loadSettings();
            s.curl = number(argv[2], 0, 1);
            saveSettings(s);
        } else if (cmd == "hands" && argc == 3) {
            Settings s = applySettingString(loadSettings(), "hands", argv[2]);
            saveSettings(s);
        } else if ((cmd == "standing" || cmd == "tracking") && argc == 2) {
            Settings s = applySettingString(loadSettings(), "mode", cmd);
            saveSettings(s);
        } else if (cmd == "--help" || cmd == "-h") {
            printUsage();
            return 0;
        } else {
            printUsage();
            return 2;
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}

#include "ui_server.hpp"
#include "vrchat_log.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace fs = std::filesystem;
using namespace poya;
using namespace std::chrono_literals;

namespace {

void check(bool cond, const char* msg) {
    if (!cond)
        throw std::runtime_error(msg);
}

struct TempDir {
    fs::path path;
    explicit TempDir(const char* prefix) {
        path = fs::temp_directory_path()
            / (std::string(prefix) + "-" + std::to_string(currentProcessId()));
        fs::remove_all(path);
        fs::create_directories(path);
    }
    ~TempDir() { fs::remove_all(path); }
};

Input makeHmd(Vec pos, double yawDeg, double pitchDeg = 0.0) {
    const double yaw = yawDeg * std::numbers::pi / 180.0;
    const double pitch = pitchDeg * std::numbers::pi / 180.0;
    Vec horizFwd { std::sin(yaw), 0.0, -std::cos(yaw) };
    Vec right = unit(cross(horizFwd, up), { 1, 0, 0 });
    Vec fwd = unit(horizFwd * std::cos(pitch) + up * std::sin(pitch), horizFwd);
    return Input { pos, right, fwd, {} };
}

void testTemplateTransformAndValidation() {
    TempDir tmp("poyasimu-calpose-test");

    Input saveIn = makeHmd({ 1.2, 1.55, -0.4 }, 35.0, 12.0);
    Skeleton savePose = calibrationPose(saveIn, 1.72);
    // Offset one tracker slightly so we verify arbitrary pose preservation too
    savePose.nodes[LeftFoot].p = savePose.nodes[LeftFoot].p + Vec { 0.05, 0.02, -0.04 };

    CalibrationPoseTemplate tpl = captureCalibrationPoseTemplate(saveIn, savePose);
    check(tpl.valid(), "captured template valid");
    saveCalibrationPoseTemplate(tpl, tmp.path);

    auto loaded = loadCalibrationPoseTemplate(tmp.path);
    check(loaded.has_value() && loaded->valid(), "loaded template valid");

    Input playIn = makeHmd({ -3.5, 0.90, 4.2 }, -120.0, -25.0);
    Skeleton replayed = evaluateCalibrationPoseTemplate(*loaded, playIn);
    check(length(replayed.nodes[Head].p - playIn.head) < 1e-9, "head uses live HMD");

    Quat saveYaw = orientation(up, horizontalForward(saveIn));
    Quat playYaw = orientation(up, horizontalForward(playIn));
    Quat deltaYaw = multiply(playYaw, conjugate(saveYaw));

    for (size_t i = 0; i < 5; ++i) {
        Vec expectedP = playIn.head + rotate(deltaYaw, savePose.nodes[Waist + i].p - saveIn.head);
        Quat expectedQ = normalize(multiply(deltaYaw, savePose.nodes[Waist + i].q));
        check(length(replayed.nodes[Waist + i].p - expectedP) < 1e-6,
              "replayed tracker position invariant under HMD translation & yaw");
        double qDot = std::abs(replayed.nodes[Waist + i].q.w * expectedQ.w
                               + replayed.nodes[Waist + i].q.x * expectedQ.x
                               + replayed.nodes[Waist + i].q.y * expectedQ.y
                               + replayed.nodes[Waist + i].q.z * expectedQ.z);
        check(qDot > 0.999999, "replayed tracker rotation invariant under HMD yaw");
    }

    // SlimeVR compatible tracker keys accepted
    {
        std::ofstream out(calibrationPosePath(tmp.path));
        out << R"({
            "version": 1,
            "trackers": {
                "body:hip": {"position":{"x":0,"y":-0.6,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "body:left_upper_leg": {"position":{"x":-0.1,"y":-1.0,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "body:right_upper_leg": {"position":{"x":0.1,"y":-1.0,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "body:left_foot": {"position":{"x":-0.1,"y":-1.5,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "body:right_foot": {"position":{"x":0.1,"y":-1.5,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}}
            }
        })";
    }
    check(loadCalibrationPoseTemplate(tmp.path).has_value(), "SlimeVR key aliases supported");

    // Reject distance > 4m
    {
        std::ofstream out(calibrationPosePath(tmp.path));
        out << R"({
            "version": 1,
            "trackers": {
                "waist": {"position":{"x":4.5,"y":0,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "left_knee": {"position":{"x":0,"y":-1,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "right_knee": {"position":{"x":0,"y":-1,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "left_foot": {"position":{"x":0,"y":-1.5,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "right_foot": {"position":{"x":0,"y":-1.5,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}}
            }
        })";
    }
    check(!loadCalibrationPoseTemplate(tmp.path).has_value(), "template > 4m rejected");

    // Reject bad quaternion norm squared (< 0.95)
    {
        std::ofstream out(calibrationPosePath(tmp.path));
        out << R"({
            "version": 1,
            "trackers": {
                "waist": {"position":{"x":0,"y":-0.6,"z":0},"rotation":{"w":0.5,"x":0,"y":0,"z":0}},
                "left_knee": {"position":{"x":0,"y":-1,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "right_knee": {"position":{"x":0,"y":-1,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "left_foot": {"position":{"x":0,"y":-1.5,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}},
                "right_foot": {"position":{"x":0,"y":-1.5,"z":0},"rotation":{"w":1,"x":0,"y":0,"z":0}}
            }
        })";
    }
    check(!loadCalibrationPoseTemplate(tmp.path).has_value(), "bad quaternion norm rejected");
}

void testStateMachineTimingAndGuards() {
    Settings s;
    s.calTriggerEnabled = true;
    s.calTriggerMode = CalTriggerMode::TouchOrPull;
    s.calTriggerHands = CalTriggerHands::Both;
    s.calTriggerThreshold = 0.15;
    s.calReleaseGraceMs = 750.0;
    s.calMaxHoldS = 15.0;
    s.calArmTimeoutS = 60.0;

    TriggerCalibrationController ctrl;
    auto t0 = TriggerCalibrationController::Clock::time_point {};

    TriggerPair released { { { true, false, false, 0.0f }, { true, false, false, 0.0f } } };
    TriggerPair shallow { { { true, true, false, 0.20f }, { true, true, false, 0.20f } } };
    TriggerPair deep { { { true, true, true, 1.0f }, { true, true, true, 1.0f } } };
    TriggerPair leftOnly { { { true, true, false, 0.25f }, { true, false, false, 0.0f } } };

    auto tick = [&](std::chrono::milliseconds elapsed, const TriggerPair& trig,
                    bool hmdValid = true, bool outputReady = true, bool vrcReset = false) {
        return ctrl.update(TriggerCalibrationController::UpdateContext {
            t0 + elapsed, s, trig, hmdValid, outputReady, true, vrcReset, true, "", "" });
    };

    // 1. Idle must ignore triggers (normal play safety)
    check(!tick(0ms, deep).holdActive && ctrl.state() == CalHoldState::Idle,
          "normal play trigger does not activate calibration pose");

    // 2. Arming while already pressed waits for release first
    check(ctrl.arm(t0 + 100ms, "manual", shallow, s), "arm succeeds while pressed");
    check(!tick(120ms, shallow).holdActive && ctrl.state() == CalHoldState::Armed,
          "already-held trigger waits for release");
    check(!tick(200ms, released).holdActive && ctrl.state() == CalHoldState::Armed,
          "release clears wait-for-release");

    // 3. Single hand does not trigger in Both mode
    check(!tick(250ms, leftOnly).holdActive && ctrl.state() == CalHoldState::Armed,
          "single hand ignored when both required");

    // 4. Shallow -> deep -> release -> 750ms grace -> idle
    auto startRes = tick(300ms, shallow);
    check(startRes.holdActive && startRes.justStarted && ctrl.state() == CalHoldState::Holding,
          "shallow pull starts hold");
    check(tick(800ms, deep).holdActive && ctrl.state() == CalHoldState::Holding,
          "deep press keeps hold active");
    // Duplicate arm while holding must not extend deadline
    check(!ctrl.arm(t0 + 900ms, "vrchat_log", deep, s), "duplicate arm rejected during hold");

    auto relRes = tick(1000ms, released);
    check(relRes.holdActive && ctrl.state() == CalHoldState::ReleaseGrace,
          "release enters 750ms grace");
    check(tick(1740ms, released).holdActive && ctrl.state() == CalHoldState::ReleaseGrace,
          "still holding before 750ms grace ends");
    auto endRes = tick(1750ms, released);
    check(!endRes.holdActive && endRes.justEnded && ctrl.state() == CalHoldState::Idle,
          "exits to idle at 750ms grace deadline");

    // 5. One-shot: pressing again after completion does not re-trigger
    check(!tick(2000ms, deep).holdActive && ctrl.state() == CalHoldState::Idle,
          "does not re-trigger after completion");

    // 6. Max hold 15s cap + locked until release + no extension via grace re-press
    check(ctrl.arm(t0 + 3000ms, "manual", released, s), "re-arm");
    check(tick(3100ms, shallow).holdActive, "second hold starts at 3100ms");
    // Release briefly and re-hold during grace: must NOT extend 15s cap (18100ms)
    check(tick(10000ms, released).holdActive && ctrl.state() == CalHoldState::ReleaseGrace,
          "enter grace mid-hold");
    check(tick(10200ms, shallow).holdActive && ctrl.state() == CalHoldState::Holding,
          "re-hold within grace");
    check(tick(18050ms, shallow).holdActive, "still active just before 15s cap");
    auto maxCap = tick(18100ms, shallow);
    check(!maxCap.holdActive && maxCap.justEnded && ctrl.state() == CalHoldState::Idle,
          "max hold 15s terminates hold");
    // Re-arming while still holding after cap still requires release
    check(ctrl.arm(t0 + 18200ms, "manual", shallow, s), "arm after cap");
    check(!tick(18250ms, shallow).holdActive, "still locked until released");
    check(!tick(18300ms, released).holdActive, "released after cap");
    check(tick(18400ms, shallow).holdActive, "fresh press works after release");

    // 7. Max hold beats grace deadline (release at 14.6s -> expires at 15.0s, not 15.35s)
    check(tick(33000ms, released).holdActive && ctrl.state() == CalHoldState::ReleaseGrace,
          "enter grace at 14.6s");
    check(tick(33350ms, released).holdActive, "still active at 14.95s");
    auto capDuringGrace = tick(33400ms, released);
    check(!capDuringGrace.holdActive && capDuringGrace.justEnded,
          "15s max cap takes precedence over 750ms grace");

    // 8. HMD loss, output disconnect, VRChat session switch cancel immediately
    check(ctrl.arm(t0 + 40000ms, "vrchat_log", released, s), "arm for cancel tests");
    check(tick(40100ms, shallow).holdActive, "hold active");
    auto hmdLost = tick(40200ms, shallow, false, true, false);
    check(!hmdLost.holdActive && hmdLost.justEnded && ctrl.state() == CalHoldState::Idle,
          "HMD loss cancels hold immediately");

    check(ctrl.arm(t0 + 41000ms, "vrchat_log", released, s), "arm for session switch");
    check(tick(41100ms, shallow).holdActive, "hold active before session switch");
    auto vrcSwitch = tick(41200ms, shallow, true, true, true);
    check(!vrcSwitch.holdActive && vrcSwitch.justEnded && ctrl.state() == CalHoldState::Idle,
          "VRChat session change cancels hold");

    // 9. Template-only mode blocks activation when template missing
    s.calPoseSource = CalPoseSource::Template;
    check(!ctrl.isPoseAvailable(s), "template-only unavailable without template");
    check(ctrl.arm(t0 + 42000ms, "manual", released, s), "arm in template-only mode");
    check(!tick(42100ms, shallow).holdActive && ctrl.state() == CalHoldState::Armed,
          "hold blocked when required template is missing");
}

void testVrchatLogWatcher() {
    TempDir tmp("poyasimu-vrclog-test");
    fs::path log1 = tmp.path / "output_log_2026-12-05_19-00-00.txt";
    {
        std::ofstream out(log1);
        out << "2026.12.05 19:00:01 Log - Preparing for calibration...\n";
    }

    VrchatLogWatcher watcher;
    auto now = std::chrono::steady_clock::now();
    // Initial attach seeks to EOF: old history must not fire
    auto r0 = watcher.poll(tmp.path, now);
    check(r0.event == VrchatLogEventKind::None && r0.activeFile == log1.filename().string(),
          "initial attach skips historical log lines");

    // Appending Preparing for calibration triggers event
    {
        std::ofstream out(log1, std::ios::app);
        out << "2026.12.05 19:05:00 Log - [FBT] Preparing for calibration...\n";
    }
    auto r1 = watcher.poll(tmp.path, now + 100ms);
    check(r1.event == VrchatLogEventKind::CalibrationPreparing,
          "appended Preparing for calibration detected");

    // Appending Calibrating trackers triggers sampling observation
    {
        std::ofstream out(log1, std::ios::app);
        out << "2026.12.05 19:05:03 Log - [FBT] Calibrating trackers...\n";
    }
    auto r2 = watcher.poll(tmp.path, now + 200ms);
    check(r2.event == VrchatLogEventKind::CalibrationSampling,
          "appended Calibrating trackers detected");

    // Switching to a newer log file reads from start
    fs::path log2 = tmp.path / "output_log_2026-12-05_20-00-00.txt";
    {
        std::ofstream out(log2);
        out << "2026.12.05 20:00:01 Log - Calibrate FBT and reload avatar...\n";
    }
    auto r3 = watcher.poll(tmp.path, now + 3s);
    check(r3.event == VrchatLogEventKind::CalibrationPreparing
              && r3.activeFile == log2.filename().string(),
          "newer VRChat log file detected from beginning");

    // Modern VRChat calibration flow: clicking Calibrate FBT reloads the SixPoint avatar
    // (emitting CalibrationPreparing); confirming calibration logs an isolated isRemeasure:True
    // (emitting CalibrationCompleted after debounce).
    {
        std::ofstream out(log2, std::ios::app);
        out << "2026.12.06 16:12:47 Debug      -  [Behaviour] Switching user to avatar foo\n";
        out << "2026.12.06 16:12:47 Debug      -  [Behaviour] Initialize Limb Avatar VRCPlayer[Local] 1 True 1\n";
        out << "2026.12.06 16:12:47 Debug      -  Measure Human Avatar Avatar isRemeasure:True\n";
        out << "2026.12.06 16:12:48 Debug      -  [Behaviour] CacheComponents: ParticleSystems 1, AudioSources 3\n";
        out << "2026.12.06 16:12:48 Debug      -  [Behaviour] Initialize SixPoint Avatar VRCPlayer[Local] 1 True 8\n";
    }
    auto r4 = watcher.poll(tmp.path, now + 3100ms);
    check(r4.event == VrchatLogEventKind::CalibrationPreparing,
          "SixPoint avatar reload enters CalibrationPreparing");
    auto r5 = watcher.poll(tmp.path, now + 3400ms);
    check(r5.event == VrchatLogEventKind::None,
          "mid-reload isRemeasure:True does not fire CalibrationCompleted");

    {
        std::ofstream out(log2, std::ios::app);
        out << "2026.12.06 16:12:59 Debug      -  Measure Human Avatar Avatar isRemeasure:True\n";
    }
    auto r6 = watcher.poll(tmp.path, now + 4000ms);
    check(r6.event == VrchatLogEventKind::None, "completion waits short debounce");
    auto r7 = watcher.poll(tmp.path, now + 4200ms);
    check(r7.event == VrchatLogEventKind::CalibrationCompleted,
          "isolated isRemeasure:True emits CalibrationCompleted");
}

void testSimulatorScenarioAndControlApi() {
    Settings s;
    Simulator sim(s);
    JsonValue ctrl = JsonValue::object();
    ctrl.set("scenario_id", JsonValue("trigger_calibration"));
    ctrl.set("loop", JsonValue(false));
    ctrl.set("action", JsonValue("play"));
    sim.applyControl(ctrl, s);

    bool sawArmed = false, sawHolding = false, sawGrace = false, sawRecovered = false;
    bool normalPlayFalseTrigger = false;

    for (int i = 0; i < 620; ++i) {
        sim.step(1.0 / 60.0, s);
        const auto& snap = sim.snapshot();
        const auto st = snap.calibration.state;
        if (st == CalHoldState::Armed)
            sawArmed = true;
        if (st == CalHoldState::Holding && snap.posture == "calibration_hold")
            sawHolding = true;
        if (st == CalHoldState::ReleaseGrace)
            sawGrace = true;
        if (sawGrace && st == CalHoldState::Idle && snap.recoveryActive)
            sawRecovered = true;
        if (sim.timeS() >= 7.4 && snap.calibration.holdOutputActive)
            normalPlayFalseTrigger = true;
    }
    check(sawArmed && sawHolding && sawGrace && sawRecovered && !normalPlayFalseTrigger,
          "trigger_calibration simulator scenario covers full lifecycle safely");

    // ControlServer <-> sendControlRequest + UiServer /api/calibration
    TempDir tmp("poyasimu-calapi-test");
    Endpoint telEp("poyasimu-cal-tel." + std::to_string(currentProcessId()));
    Endpoint ctrlEp("poyasimu-cal-ctrl." + std::to_string(currentProcessId()));

    ControlServer ctrlServer(ctrlEp);
    std::atomic<bool> stopCtrl { false };
    std::thread ctrlThread([&] {
        while (!stopCtrl.load()) {
            ctrlServer.poll([](const JsonValue& req) {
                JsonValue resp = JsonValue::object();
                resp.set("ok", JsonValue(true));
                resp.set("echo_action", *req.find("action"));
                return resp;
            },
                            std::chrono::steady_clock::now());
            std::this_thread::sleep_for(5ms);
        }
    });

    JsonValue req = JsonValue::object();
    req.set("action", JsonValue("arm"));
    auto ctrlResp = sendControlRequest(req, ctrlEp, 1000);
    stopCtrl = true;
    ctrlThread.join();
    check(ctrlResp.has_value() && ctrlResp->find("ok")->asBool()
              && ctrlResp->find("echo_action")->asString() == "arm",
          "ControlServer round-trip works");

    // Verify UiServer /api/calibration against simulator
    UiServer ui(UiServerOptions { "127.0.0.1", 0, tmp.path, {}, telEp, ctrlEp });
    ui.start();
    std::atomic<bool> stopUi { false };
    std::thread uiThread([&] { ui.runLoop(stopUi); });
    const uint16_t port = ui.boundPort();

    auto post = [&](const std::string& path, const std::string& body,
                    const std::string& extraHdr = "") {
        ensureSocketsInitialized();
#ifdef _WIN32
        SocketHandle fd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
#else
        SocketHandle fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
#endif
        sockaddr_in addr { };
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
        check(::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0, "connect ui");
        std::ostringstream oss;
        oss << "POST " << path << " HTTP/1.1\r\nHost: 127.0.0.1:" << port
            << "\r\nContent-Type: application/json\r\nContent-Length: " << body.size() << "\r\n"
            << extraHdr << "Connection: close\r\n\r\n"
            << body;
        std::string raw = oss.str();
        check(socketSend(fd, raw.data(), raw.size(), false) == static_cast<ptrdiff_t>(raw.size()),
              "send post");
        std::string resp;
        char buf[4096];
        while (true) {
            PollFd pfd { fd, POLLIN, 0 };
            if (socketPoll(&pfd, 1, 2000) <= 0)
                break;
            ptrdiff_t n = socketRecv(fd, buf, sizeof(buf), false);
            if (n <= 0)
                break;
            resp.append(buf, static_cast<size_t>(n));
        }
        closeSocket(fd);
        return resp;
    };

    auto badOrigin = post("/api/calibration", R"({"action":"arm"})",
                          "Origin: https://evil.example\r\n");
    check(badOrigin.find("403 Forbidden") != std::string::npos, "calibration POST rejects bad origin");

    auto capResp = post("/api/calibration", R"({"action":"capture_pose"})");
    check(capResp.find("200 OK") != std::string::npos && fs::exists(calibrationPosePath(tmp.path)),
          "POST /api/calibration capture_pose saves template");

    auto armResp = post("/api/calibration", R"({"action":"arm"})");
    check(armResp.find("200 OK") != std::string::npos && armResp.find("\"armed\"") != std::string::npos,
          "POST /api/calibration arm transitions simulator to armed");

    auto clrResp = post("/api/calibration", R"({"action":"clear_pose"})");
    check(clrResp.find("200 OK") != std::string::npos && !fs::exists(calibrationPosePath(tmp.path)),
          "POST /api/calibration clear_pose removes template");

    stopUi = true;
    ui.stop();
    uiThread.join();
}

}

int main() {
    try {
        testTemplateTransformAndValidation();
        testStateMachineTimingAndGuards();
        testVrchatLogWatcher();
        testSimulatorScenarioAndControlApi();
        std::cout << "Trigger calibration template, state machine, VRChat log watcher and API tests passed.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}

#include "trigger_cal.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include "platform.hpp"

namespace fs = std::filesystem;

namespace poya {

namespace {

constexpr double kMaxTemplateDistanceM = 4.0;
constexpr double kMinQuatNormSq = 0.95;
constexpr double kMaxQuatNormSq = 1.05;
constexpr size_t kMaxCalEvents = 20;

int64_t nowWallMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

Quat hmdYawQuat(const Input& in) { return orientation(up, horizontalForward(in)); }

std::array<const char*, 5> slimeAliases() {
    return {
        "body:hip",
        "body:left_upper_leg",
        "body:right_upper_leg",
        "body:left_foot",
        "body:right_foot",
    };
}

bool parseVecObj(const JsonValue& v, Vec& out) {
    if (v.isArray() && v.asArray().size() == 3) {
        const auto& a = v.asArray();
        if (!a[0].isNumber() || !a[1].isNumber() || !a[2].isNumber())
            return false;
        out = { a[0].asNumber(), a[1].asNumber(), a[2].asNumber() };
        return finite(out);
    }
    if (v.isObject()) {
        const auto* x = v.find("x");
        const auto* y = v.find("y");
        const auto* z = v.find("z");
        if (!x || !y || !z || !x->isNumber() || !y->isNumber() || !z->isNumber())
            return false;
        out = { x->asNumber(), y->asNumber(), z->asNumber() };
        return finite(out);
    }
    return false;
}

bool parseQuatObj(const JsonValue& v, Quat& out) {
    if (v.isArray() && v.asArray().size() == 4) {
        const auto& a = v.asArray();
        if (!a[0].isNumber() || !a[1].isNumber() || !a[2].isNumber() || !a[3].isNumber())
            return false;
        out = { a[0].asNumber(), a[1].asNumber(), a[2].asNumber(), a[3].asNumber() };
        return finite(out);
    }
    if (v.isObject()) {
        const auto* w = v.find("w");
        const auto* x = v.find("x");
        const auto* y = v.find("y");
        const auto* z = v.find("z");
        if (!w || !x || !y || !z || !w->isNumber() || !x->isNumber() || !y->isNumber()
            || !z->isNumber())
            return false;
        out = { w->asNumber(), x->asNumber(), y->asNumber(), z->asNumber() };
        return finite(out);
    }
    return false;
}

bool singleTriggerActive(const ControllerTrigger& t, const Settings& s) {
    if (!t.connected)
        return false;
    switch (s.calTriggerMode) {
    case CalTriggerMode::TouchOrPull:
        return t.touched || t.clicked || t.value >= static_cast<float>(s.calTriggerThreshold);
    case CalTriggerMode::ShallowPull:
        return t.clicked || t.value >= static_cast<float>(s.calTriggerThreshold);
    case CalTriggerMode::TouchOnly:
        return t.touched || t.clicked;
    }
    return false;
}

}

bool CalibrationPoseTemplate::valid() const {
    for (const Pose& p : localPoses) {
        if (!finite(p.p) || length(p.p) > kMaxTemplateDistanceM)
            return false;
        if (!finite(p.q))
            return false;
        double nsq = normSquared(p.q);
        if (!(nsq >= kMinQuatNormSq && nsq <= kMaxQuatNormSq))
            return false;
    }
    return true;
}

fs::path calibrationPosePath(const fs::path& dir) { return dir / "calibration_pose.json"; }

CalibrationPoseTemplate captureCalibrationPoseTemplate(const Input& in, const Skeleton& body) {
    if (!finite(in.head) || !finite(in.headRight) || !finite(in.forward))
        throw std::invalid_argument("Invalid HMD input while capturing calibration pose");
    Quat invYaw = conjugate(hmdYawQuat(in));
    CalibrationPoseTemplate tpl { };
    tpl.savedAtMs = nowWallMs();
    for (size_t i = 0; i < 5; ++i) {
        const Pose& src = body.nodes[Waist + i];
        if (!finite(src.p) || !finite(src.q))
            throw std::invalid_argument("Invalid tracker pose while capturing calibration pose");
        tpl.localPoses[i].p = rotate(invYaw, src.p - in.head);
        tpl.localPoses[i].q = normalize(multiply(invYaw, normalize(src.q)));
    }
    if (!tpl.valid())
        throw std::invalid_argument("Captured calibration pose failed validation");
    return tpl;
}

Skeleton evaluateCalibrationPoseTemplate(const CalibrationPoseTemplate& tpl, const Input& in) {
    if (!tpl.valid())
        throw std::invalid_argument("Calibration pose template is invalid");
    Skeleton s { };
    Quat yaw = hmdYawQuat(in);
    s.nodes[Head] = { in.head, orientation(cross(in.headRight, in.forward), in.forward) };
    for (size_t i = 0; i < 5; ++i) {
        const Pose& loc = tpl.localPoses[i];
        s.nodes[Waist + i].p = in.head + rotate(yaw, loc.p);
        s.nodes[Waist + i].q = normalize(multiply(yaw, normalize(loc.q)));
    }
    s.nodes[Chest] = { blend(in.head, s.nodes[Waist].p, 0.45), yaw };
    return s;
}

std::optional<CalibrationPoseTemplate> loadCalibrationPoseTemplate(const fs::path& dir) {
    const auto path = calibrationPosePath(dir);
    if (!fs::exists(path))
        return std::nullopt;
    try {
        std::ifstream f(path);
        if (!f)
            return std::nullopt;
        std::string content(std::istreambuf_iterator<char>(f), {});
        if (content.empty())
            return std::nullopt;
        JsonValue root = parseJson(content);
        if (!root.isObject())
            return std::nullopt;
        if (const auto* ver = root.find("version")) {
            if (!ver->isNumber() || ver->asNumber() != 1.0)
                return std::nullopt;
        }
        const auto* trackers = root.find("trackers");
        if (!trackers || !trackers->isObject())
            return std::nullopt;

        CalibrationPoseTemplate tpl { };
        if (const auto* ts = root.find("saved_at_ms"); ts && ts->isNumber())
            tpl.savedAtMs = static_cast<int64_t>(ts->asNumber());

        const auto aliases = slimeAliases();
        for (size_t i = 0; i < 5; ++i) {
            const JsonValue* entry = trackers->find(roles[i]);
            if (!entry)
                entry = trackers->find(aliases[i]);
            if (!entry || !entry->isObject())
                return std::nullopt;
            const JsonValue* pos = entry->find("position");
            if (!pos)
                pos = entry->find("p");
            const JsonValue* rot = entry->find("rotation");
            if (!rot)
                rot = entry->find("q");
            if (!pos || !rot || !parseVecObj(*pos, tpl.localPoses[i].p)
                || !parseQuatObj(*rot, tpl.localPoses[i].q))
                return std::nullopt;
        }
        if (!tpl.valid())
            return std::nullopt;
        return tpl;
    } catch (...) {
        return std::nullopt;
    }
}

void saveCalibrationPoseTemplate(const CalibrationPoseTemplate& tpl, const fs::path& dir) {
    if (!tpl.valid())
        throw std::invalid_argument("Cannot save invalid calibration pose template");
    fs::create_directories(dir);

    JsonValue trackers = JsonValue::object();
    for (size_t i = 0; i < 5; ++i) {
        const Pose& p = tpl.localPoses[i];
        JsonValue pos = JsonValue::object();
        pos.set("x", JsonValue(p.p.x));
        pos.set("y", JsonValue(p.p.y));
        pos.set("z", JsonValue(p.p.z));

        JsonValue rot = JsonValue::object();
        rot.set("w", JsonValue(p.q.w));
        rot.set("x", JsonValue(p.q.x));
        rot.set("y", JsonValue(p.q.y));
        rot.set("z", JsonValue(p.q.z));

        JsonValue item = JsonValue::object();
        item.set("position", std::move(pos));
        item.set("rotation", std::move(rot));
        trackers.set(roles[i], std::move(item));
    }

    JsonValue root = JsonValue::object();
    root.set("version", JsonValue(1));
    root.set("saved_at_ms", JsonValue(tpl.savedAtMs > 0 ? tpl.savedAtMs : nowWallMs()));
    root.set("trackers", std::move(trackers));

    const auto target = calibrationPosePath(dir);
    const auto tmp = dir / ("calibration_pose.json." + std::to_string(currentProcessId()) + ".tmp");
    {
        std::ofstream out(tmp);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << dumpJson(root, true) << '\n';
        out.close();
    }
    atomicReplaceFile(tmp, target);
}

bool deleteCalibrationPoseTemplate(const fs::path& dir) {
    std::error_code ec;
    return fs::remove(calibrationPosePath(dir), ec);
}

bool evaluateTriggerHoldInput(const TriggerPair& triggers, const Settings& settings) {
    bool left = singleTriggerActive(triggers[0], settings);
    bool right = singleTriggerActive(triggers[1], settings);
    switch (settings.calTriggerHands) {
    case CalTriggerHands::Both: return left && right;
    case CalTriggerHands::Either: return left || right;
    case CalTriggerHands::Left: return left;
    case CalTriggerHands::Right: return right;
    }
    return false;
}

std::string_view calHoldStateName(CalHoldState state) {
    switch (state) {
    case CalHoldState::Idle: return "idle";
    case CalHoldState::Armed: return "armed";
    case CalHoldState::Holding: return "holding";
    case CalHoldState::ReleaseGrace: return "release_grace";
    }
    return "idle";
}

JsonValue triggerCalStatusToJson(const TriggerCalStatus& st) {
    JsonValue root = JsonValue::object();
    root.set("state", JsonValue(calHoldStateName(st.state)));
    root.set("hold_output_active", JsonValue(st.holdOutputActive));
    root.set("pose_available", JsonValue(st.poseAvailable));
    root.set("template_loaded", JsonValue(st.templateLoaded));
    root.set("template_saved_at_ms", JsonValue(st.templateSavedAtMs));
    root.set("hold_input_active", JsonValue(st.holdInputActive));
    root.set("waiting_for_release", JsonValue(st.waitingForRelease));
    root.set("locked_until_release", JsonValue(st.lockedUntilRelease));
    root.set("arm_reason", JsonValue(st.armReason));
    root.set("last_transition_reason", JsonValue(st.lastTransitionReason));
    root.set("arm_remaining_s", JsonValue(st.armRemainingS));
    root.set("hold_elapsed_s", JsonValue(st.holdElapsedS));
    root.set("hold_remaining_s", JsonValue(st.holdRemainingS));
    root.set("grace_remaining_ms", JsonValue(st.graceRemainingMs));
    root.set("vrchat_active", JsonValue(st.vrchatActive));
    root.set("vrchat_log_file", JsonValue(st.vrchatLogFile));
    root.set("last_vrchat_log_event", JsonValue(st.lastVrchatLogEvent));

    JsonValue::Array trigs;
    for (const auto& t : st.triggers) {
        JsonValue item = JsonValue::object();
        item.set("connected", JsonValue(t.connected));
        item.set("touched", JsonValue(t.touched));
        item.set("clicked", JsonValue(t.clicked));
        item.set("value", JsonValue(t.value));
        trigs.push_back(std::move(item));
    }
    root.set("triggers", JsonValue(std::move(trigs)));

    JsonValue::Array evs;
    for (const auto& e : st.events) {
        JsonValue item = JsonValue::object();
        item.set("timestamp_ms", JsonValue(e.timestampMs));
        item.set("from", JsonValue(e.fromState));
        item.set("to", JsonValue(e.toState));
        item.set("reason", JsonValue(e.reason));
        evs.push_back(std::move(item));
    }
    root.set("events", JsonValue(std::move(evs)));
    return root;
}

void TriggerCalibrationController::setTemplate(std::optional<CalibrationPoseTemplate> tpl) {
    if (tpl && tpl->valid())
        template_ = std::move(tpl);
    else
        template_.reset();
    status_.templateLoaded = template_.has_value();
    status_.templateSavedAtMs = template_ ? template_->savedAtMs : 0;
}

bool TriggerCalibrationController::isPoseAvailable(const Settings& settings) const {
    if (settings.calPoseSource == CalPoseSource::Template)
        return template_.has_value() && template_->valid();
    return true;
}

void TriggerCalibrationController::recordTransition(CalHoldState next, std::string_view reason,
                                                    std::optional<std::string>& logOut) {
    const std::string fromStr(calHoldStateName(state_));
    const std::string toStr(calHoldStateName(next));
    state_ = next;
    lastTransitionReason_ = std::string(reason);
    if (next == CalHoldState::Idle)
        armReason_.clear();

    CalTransitionEvent ev { nowWallMs(), fromStr, toStr, std::string(reason) };
    events_.push_back(ev);
    if (events_.size() > kMaxCalEvents)
        events_.erase(events_.begin());
    logOut = "Calibration hold: " + fromStr + " -> " + toStr + " (" + std::string(reason) + ")";
}

bool TriggerCalibrationController::arm(Clock::time_point now, std::string_view reason,
                                       const TriggerPair& currentTriggers,
                                       const Settings& settings) {
    if (!settings.calTriggerEnabled)
        return false;
    // Never extend or restart an active hold/grace window with duplicate arm requests.
    if (state_ == CalHoldState::Holding || state_ == CalHoldState::ReleaseGrace)
        return false;

    const bool currentlyPressed = evaluateTriggerHoldInput(currentTriggers, settings);
    waitingForRelease_ = currentlyPressed;
    armReason_ = std::string(reason);
    const auto timeout = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(std::clamp(settings.calArmTimeoutS, 1.0, 600.0)));
    armExpiresAt_ = now + timeout;

    if (state_ != CalHoldState::Armed) {
        std::optional<std::string> ignored;
        recordTransition(CalHoldState::Armed, "armed:" + std::string(reason), ignored);
    }
    status_.state = state_;
    status_.armReason = armReason_;
    status_.waitingForRelease = waitingForRelease_;
    status_.events = events_;
    return true;
}

bool TriggerCalibrationController::cancel(Clock::time_point, std::string_view reason) {
    if (state_ == CalHoldState::Idle)
        return false;
    std::optional<std::string> ignored;
    recordTransition(CalHoldState::Idle, reason, ignored);
    waitingForRelease_ = false;
    status_.state = state_;
    status_.holdOutputActive = false;
    status_.lastTransitionReason = lastTransitionReason_;
    status_.events = events_;
    return true;
}

TriggerCalibrationController::UpdateResult TriggerCalibrationController::update(
    const UpdateContext& ctx) {
    UpdateResult result { };
    const bool wasHolding = isHolding();
    const bool holdInput = evaluateTriggerHoldInput(ctx.triggers, ctx.settings);
    const bool poseAvailable = isPoseAvailable(ctx.settings);

    if (!holdInput) {
        waitingForRelease_ = false;
        lockedUntilRelease_ = false;
    }

    auto abortToIdle = [&](std::string_view reason) {
        if (state_ != CalHoldState::Idle) {
            recordTransition(CalHoldState::Idle, reason, result.transitionLog);
            waitingForRelease_ = false;
            if (wasHolding)
                result.justEnded = true;
        }
    };

    if (!ctx.settings.calTriggerEnabled) {
        abortToIdle("disabled");
    } else if (!ctx.hmdValid) {
        abortToIdle("hmd_lost");
    } else if (!ctx.outputReady) {
        abortToIdle("output_disconnected");
    } else if (ctx.vrchatSessionReset) {
        abortToIdle("vrchat_session_changed");
    } else if (isHolding() && !poseAvailable) {
        abortToIdle("pose_unavailable");
    } else if (isHolding() && !ctx.eligibleForPoseHold) {
        abortToIdle("not_tracking");
    } else {
        const auto maxHold = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(std::clamp(ctx.settings.calMaxHoldS, 1.0, 60.0)));
        const auto releaseGrace = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double, std::milli>(
                std::clamp(ctx.settings.calReleaseGraceMs, 0.0, 5000.0)));

        switch (state_) {
        case CalHoldState::Idle:
            break;
        case CalHoldState::Armed:
            if (ctx.now >= armExpiresAt_) {
                recordTransition(CalHoldState::Idle, "arm_timeout", result.transitionLog);
            } else if (!waitingForRelease_ && !lockedUntilRelease_ && holdInput
                       && ctx.eligibleForPoseHold && poseAvailable) {
                holdStartedAt_ = ctx.now;
                recordTransition(CalHoldState::Holding, "trigger_hold_start", result.transitionLog);
                result.justStarted = true;
            }
            break;
        case CalHoldState::Holding:
            if (ctx.now - holdStartedAt_ >= maxHold) {
                lockedUntilRelease_ = holdInput;
                recordTransition(CalHoldState::Idle, "max_hold_reached", result.transitionLog);
                result.justEnded = true;
            } else if (!holdInput) {
                if (releaseGrace <= Clock::duration::zero()) {
                    recordTransition(CalHoldState::Idle, "released", result.transitionLog);
                    result.justEnded = true;
                } else {
                    graceStartedAt_ = ctx.now;
                    recordTransition(CalHoldState::ReleaseGrace, "release_grace",
                                     result.transitionLog);
                }
            }
            break;
        case CalHoldState::ReleaseGrace: {
            const auto maxDeadline = holdStartedAt_ + maxHold;
            const auto graceDeadline = graceStartedAt_ + releaseGrace;
            if (ctx.now >= maxDeadline) {
                lockedUntilRelease_ = holdInput;
                recordTransition(CalHoldState::Idle, "max_hold_reached", result.transitionLog);
                result.justEnded = true;
            } else if (ctx.now >= graceDeadline) {
                recordTransition(CalHoldState::Idle, "grace_expired", result.transitionLog);
                result.justEnded = true;
            } else if (holdInput) {
                // Re-engaging during grace continues against the original max-hold start time.
                recordTransition(CalHoldState::Holding, "reheld_within_grace",
                                 result.transitionLog);
            }
            break;
        }
        }
    }

    result.holdActive = isHolding();

    status_.state = state_;
    status_.holdOutputActive = result.holdActive;
    status_.poseAvailable = poseAvailable;
    status_.templateLoaded = template_.has_value();
    status_.templateSavedAtMs = template_ ? template_->savedAtMs : 0;
    status_.holdInputActive = holdInput;
    status_.waitingForRelease = waitingForRelease_;
    status_.lockedUntilRelease = lockedUntilRelease_;
    status_.armReason = armReason_;
    status_.lastTransitionReason = lastTransitionReason_;
    status_.triggers = ctx.triggers;
    status_.vrchatActive = ctx.vrchatActive;
    status_.vrchatLogFile = ctx.vrchatLogFile;
    status_.lastVrchatLogEvent = ctx.lastVrchatLogEvent;
    status_.events = events_;

    status_.armRemainingS = 0.0;
    status_.holdElapsedS = 0.0;
    status_.holdRemainingS = 0.0;
    status_.graceRemainingMs = 0.0;

    if (state_ == CalHoldState::Armed && armExpiresAt_ > ctx.now) {
        status_.armRemainingS = std::chrono::duration<double>(armExpiresAt_ - ctx.now).count();
    } else if (state_ == CalHoldState::Holding || state_ == CalHoldState::ReleaseGrace) {
        double elapsed = std::chrono::duration<double>(ctx.now - holdStartedAt_).count();
        status_.holdElapsedS = std::max(0.0, elapsed);
        status_.holdRemainingS = std::max(0.0, ctx.settings.calMaxHoldS - status_.holdElapsedS);
        if (state_ == CalHoldState::ReleaseGrace) {
            double graceElapsedMs
                = std::chrono::duration<double, std::milli>(ctx.now - graceStartedAt_).count();
            double byGrace = std::max(0.0, ctx.settings.calReleaseGraceMs - graceElapsedMs);
            double byMax = status_.holdRemainingS * 1000.0;
            status_.graceRemainingMs = std::min(byGrace, byMax);
        }
    }

    return result;
}

std::optional<Skeleton> TriggerCalibrationController::evaluateCalibrationPose(
    const Input& in, const Settings& settings) const {
    switch (settings.calPoseSource) {
    case CalPoseSource::Builtin:
        return calibrationPose(in, settings.heightM);
    case CalPoseSource::Template:
        if (!template_ || !template_->valid())
            return std::nullopt;
        return evaluateCalibrationPoseTemplate(*template_, in);
    case CalPoseSource::Auto:
        if (template_ && template_->valid())
            return evaluateCalibrationPoseTemplate(*template_, in);
        return calibrationPose(in, settings.heightM);
    }
    return calibrationPose(in, settings.heightM);
}

}

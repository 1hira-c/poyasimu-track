#include "simulator.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace poya {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kSimTick = 1.0 / 60.0;

Bed makeReferenceBed(const Settings& s) {
    return Bed { s.heightM, s.curl, { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 1.65 }, s.seatedEyeHeightM };
}

double smoothstep(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

double rampWindow(double t, double start, double riseEnd, double fallStart, double end) {
    if (t <= start || t >= end)
        return 0.0;
    if (t < riseEnd)
        return smoothstep((t - start) / std::max(1e-6, riseEnd - start));
    if (t <= fallStart)
        return 1.0;
    return 1.0 - smoothstep((t - fallStart) / std::max(1e-6, end - fallStart));
}

struct SamplePose {
    double angleDeg { 0.0 };
    double x { 0.0 };
    double y { 0.18 };
    double z { 0.0 };
    double pitchDeg { 0.0 };
    bool neckArc { false };
    bool leftHand { true };
    bool rightHand { true };
    double handShiftX { 0.0 };
    bool trackingLost { false };
    TriggerPair triggers { { { true, false, false, 0.0f }, { true, false, false, 0.0f } } };
    bool logPreparingArm { false };
};

Input buildInputFromSample(const SamplePose& p, double scale) {
    const double angle = p.angleDeg * kDegToRad;
    const double pitch = p.pitchDeg * kDegToRad;
    const Vec upVec { 0.0, 1.0, 0.0 };
    const Vec footVec { 0.0, 0.0, 1.0 };
    const Vec leftVec { 1.0, 0.0, 0.0 };

    const Vec localForward = upVec * std::cos(pitch) + footVec * std::sin(pitch);
    const Vec headRight = leftVec * (-std::cos(angle)) + localForward * std::sin(angle);
    const Vec forward = leftVec * std::sin(angle) + localForward * std::cos(angle);

    double hx = p.x;
    double hy = p.y;
    if (p.neckArc) {
        hx += 0.09 * scale * std::sin(angle);
        hy -= 0.09 * scale * (1.0 - std::cos(angle));
    }

    Input in { { hx, hy, p.z }, headRight, forward, {} };
    if (p.leftHand)
        in.hands[0] = Vec { hx + 0.23 * scale + p.handShiftX, 0.09, p.z + 0.32 * scale };
    if (p.rightHand)
        in.hands[1] = Vec { hx - 0.20 * scale + p.handShiftX, 0.10, p.z + 0.37 * scale };
    return in;
}

const ScenarioInfo* findScenario(std::string_view id) {
    for (const auto& sc : simulatorScenarios()) {
        if (sc.id == id)
            return &sc;
    }
    return nullptr;
}

SamplePose evaluateScenario(std::string_view id, double t) {
    SamplePose p;
    if (id == "face_turn") {
        p.neckArc = true;
        if (t < 4.0) {
            p.angleDeg = 72.0 * rampWindow(t, 0.5, 1.5, 2.5, 3.5);
        } else {
            p.angleDeg = -72.0 * rampWindow(t, 4.5, 5.5, 6.5, 7.5);
        }
        return p;
    }
    if (id == "pillow_lift") {
        double w = rampWindow(t, 0.8, 1.8, 4.2, 5.2);
        p.y = 0.18 + 0.13 * w;
        p.z = -0.02 * w;
        p.angleDeg = 30.0 * w;
        return p;
    }
    if (id == "roll_left") {
        double w = rampWindow(t, 1.0, 2.2, 6.8, 8.2);
        p.angleDeg = 79.0 * w;
        p.x = 0.125 * w;
        p.handShiftX = 0.08 * w;
        return p;
    }
    if (id == "roll_right") {
        double w = rampWindow(t, 1.0, 2.2, 6.8, 8.2);
        p.angleDeg = -79.0 * w;
        p.x = -0.125 * w;
        p.handShiftX = -0.08 * w;
        return p;
    }
    if (id == "seated_flex_compare") {
        // Sit up -> deep forward knee-hug -> sit tall -> scoot sideways & forward -> lie back down.
        if (t < 3.0) {
            double w = smoothstep((t - 0.5) / 1.8);
            double pitch = w * 1.45;
            p.y = 0.14 + 0.67 * std::sin(pitch);
            p.z = 0.67 * (1.0 - std::cos(pitch));
            p.pitchDeg = 75.0 * w;
        } else if (t < 7.5) {
            double w = rampWindow(t, 3.2, 4.4, 5.8, 7.2);
            double lean = w * 1.10;
            p.y = 0.135 + 0.665 * std::cos(lean);
            p.z = 0.60 + 0.665 * std::sin(lean);
            p.pitchDeg = 75.0 + 35.0 * w;
        } else if (t < 12.5) {
            double sx = rampWindow(t, 7.8, 8.8, 9.6, 10.4);
            double sz = rampWindow(t, 10.4, 11.2, 11.8, 12.4);
            p.x = 0.42 * sx;
            p.y = 0.80;
            p.z = 0.60 + 0.52 * sz;
            p.pitchDeg = 75.0;
        } else {
            double w = 1.0 - smoothstep((t - 12.8) / 2.2);
            double pitch = w * 1.45;
            p.y = 0.14 + 0.67 * std::sin(pitch);
            p.z = 0.60 * (1.0 - std::cos(pitch));
            p.pitchDeg = 75.0 * w;
        }
        return p;
    }
    if (id == "long_sitting") {
        if (t < 5.5) {
            double w = rampWindow(t, 1.0, 2.5, 5.5, 5.5);
            p.y = 0.18 + (0.80 - 0.18) * w;
            p.z = 0.51 * w;
            p.pitchDeg = 75.0 * w;
        } else if (t < 8.5) {
            double w = smoothstep((t - 5.5) / 1.0);
            p.y = 0.80 + (0.38 - 0.80) * w;
            p.z = 0.51 + (0.22 - 0.51) * w;
            p.pitchDeg = 75.0 + (35.0 - 75.0) * w;
        } else {
            double w = smoothstep((t - 8.5) / 1.0);
            p.y = 0.38 + (0.18 - 0.38) * w;
            p.z = 0.22 * (1.0 - w);
            p.pitchDeg = 35.0 * (1.0 - w);
        }
        return p;
    }
    if (id == "tracking_loss") {
        if (t < 2.2) {
            double w = smoothstep((t - 0.3) / 0.9);
            p.angleDeg = 79.0 * w;
            p.x = 0.125 * w;
            p.handShiftX = 0.08 * w;
        } else if (t < 3.4) {
            p.trackingLost = true;
            p.angleDeg = 79.0;
            p.x = 0.125;
        } else {
            double back = 1.0 - smoothstep((t - 5.8) / 1.0);
            p.angleDeg = -79.0 * back;
            p.x = -0.125 * back;
            p.handShiftX = -0.08 * back;
        }
        return p;
    }
    if (id == "trigger_calibration") {
        // 0..1.5s supine -> 1.5s VRChat log arms -> 2.2..3.2s shallow pull -> 3.2..4.2s deep click
        // -> 4.2s release (750ms grace -> smooth recovery) -> 7.5..8.2s normal-play click (must not re-trigger)
        if (t >= 1.5 && t < 2.2)
            p.logPreparingArm = true;
        if (t >= 2.2 && t < 3.2) {
            p.triggers[0] = { true, true, false, 0.25f };
            p.triggers[1] = { true, true, false, 0.25f };
        } else if (t >= 3.2 && t < 4.2) {
            p.triggers[0] = { true, true, true, 1.0f };
            p.triggers[1] = { true, true, true, 1.0f };
        } else if (t >= 7.5 && t < 8.2) {
            p.triggers[0] = { true, true, true, 1.0f };
            p.triggers[1] = { true, true, true, 1.0f };
        }
        return p;
    }

    // demo_cycle (24s): supine -> face turn -> pillow lift -> left roll -> right roll -> sitting -> loss/recovery
    if (t >= 2.0 && t < 5.0) {
        p.neckArc = true;
        double phase = t - 2.0;
        p.angleDeg = phase < 1.5 ? 70.0 * rampWindow(phase, 0.0, 0.6, 0.9, 1.5)
                                 : -70.0 * rampWindow(phase, 1.5, 2.1, 2.4, 3.0);
    } else if (t >= 5.0 && t < 7.0) {
        double w = rampWindow(t, 5.0, 5.6, 6.4, 7.0);
        p.y = 0.18 + 0.13 * w;
        p.z = -0.02 * w;
    } else if (t >= 7.0 && t < 12.5) {
        double w = rampWindow(t, 7.0, 8.0, 11.0, 12.2);
        p.angleDeg = 79.0 * w;
        p.x = 0.125 * w;
        p.handShiftX = 0.08 * w;
    } else if (t >= 12.5 && t < 18.0) {
        double w = rampWindow(t, 12.5, 13.5, 16.5, 17.7);
        p.angleDeg = -79.0 * w;
        p.x = -0.125 * w;
        p.handShiftX = -0.08 * w;
    } else if (t >= 18.0 && t < 22.0) {
        double w = rampWindow(t, 18.0, 19.0, 20.6, 21.8);
        p.y = 0.18 + (0.80 - 0.18) * w;
        p.z = 0.51 * w;
        p.pitchDeg = 75.0 * w;
    } else if (t >= 22.0 && t < 23.0) {
        p.trackingLost = true;
    }
    return p;
}

}

const std::vector<ScenarioInfo>& simulatorScenarios() {
    static const std::vector<ScenarioInfo> scenarios {
        { "demo_cycle", "総合デモサイクル", 24.0,
          "仰向け→顔回し→枕直し→左右寝返り→長座→追跡喪失復帰を一通り再生" },
        { "face_turn", "顔だけ回転 (首弧)", 8.0,
          "首回りの弧で頭を±72°傾け、寝返りに誤認されないことを確認" },
        { "pillow_lift", "枕直し (頭持ち上げ)", 6.0,
          "頭を0.31mまで持ち上げても長座に切り替わらないことを確認" },
        { "roll_left", "左向き寝返り", 10.0,
          "左へ寝返りして保持した後、仰向けに戻る挙動を確認" },
        { "roll_right", "右向き寝返り", 10.0,
          "右へ寝返りして保持した後、仰向けに戻る挙動を確認" },
        { "long_sitting", "長座・ヒステリシス", 12.0,
          "長座(0.80m)→中間高さ(0.38m維持)→再び横になる遷移を確認" },
        { "seated_flex_compare", "座位前屈・ずり移動 (背骨比較)", 16.0,
          "起き上がり→深い前屈(膝抱え)→横/前へのずり移動→仰向け復帰（spine_model flex/locked 比較用）" },
        { "tracking_loss", "追跡喪失と復帰補間", 8.0,
          "寝返り中に1.2秒追跡喪失し、反対側姿勢へ0.65秒かけて滑らか復帰" },
        { "trigger_calibration", "トリガー式FBT較正", 10.0,
          "ログ自動許可→浅押しで較正姿勢→深押し確定→750ms猶予後に復帰→通常押し非発火を確認" },
    };
    return scenarios;
}

Simulator::Simulator(const Settings& initialSettings)
    : settings_(initialSettings)
    , bed_(makeReferenceBed(initialSettings))
    , solver_(bed_) {
    solver_.setRollFollowAngle(settings_.rollMode == RollMode::Angle);
    solver_.setFlexibleSpine(settings_.spineModel == SpineModel::Flex);
    advanceFrame(kSimTick, settings_, false);
}

void Simulator::resetSimulation(const Settings& s) {
    settings_ = s;
    bed_ = makeReferenceBed(s);
    solver_ = Solver(bed_);
    solver_.setRollFollowAngle(s.rollMode == RollMode::Angle);
    solver_.setFlexibleSpine(s.spineModel == SpineModel::Flex);
    recovery_ = Recovery { };
    last_ = Frame { };
    haveLast_ = false;
    wasLost_ = false;
    maxStep_ = { };
    simTime_ = 0.0;
    scenarioArmedThisCycle_ = false;
    lastSimLogEvent_.clear();
    triggerCal_.cancel(simClock_, "sim_reset");
    ++overlayReference_;
}

void Simulator::syncTemplate(const std::filesystem::path& dir) {
    triggerCal_.setTemplate(loadCalibrationPoseTemplate(dir));
}

void Simulator::syncSettings(const Settings& s) {
    const bool bodyChanged = s.heightM != settings_.heightM
        || s.seatedEyeHeightM != settings_.seatedEyeHeightM;
    const bool modeChanged = s.mode != settings_.mode;

    if (bodyChanged) {
        resetSimulation(s);
        advanceFrame(kSimTick, settings_, false);
        return;
    }

    settings_ = s;
    bed_.curl = s.curl;
    solver_.setCurl(s.curl);
    solver_.setRollFollowAngle(s.rollMode == RollMode::Angle);
    solver_.setFlexibleSpine(s.spineModel == SpineModel::Flex);
    if (modeChanged) {
        wasLost_ = true;
        ++overlayReference_;
        if (!playing_ && controlMode_ == SimControlMode::Scenario)
            advanceFrame(kSimTick, settings_, false);
    } else if (!playing_ && controlMode_ == SimControlMode::Scenario) {
        snapshot_.settings = settings_;
        snapshot_.handsMask = settings_.handsMask();
        snapshot_.bed = bed_;
    }
}

void Simulator::seekScenario(double targetTimeS, const Settings& s) {
    const auto* sc = findScenario(scenarioId_);
    double duration = sc ? sc->durationS : 24.0;
    targetTimeS = std::clamp(targetTimeS, 0.0, duration);

    resetSimulation(s);
    int steps = static_cast<int>(std::round(targetTimeS / kSimTick));
    for (int i = 0; i < steps; ++i)
        advanceFrame(kSimTick, s, true);
    if (steps == 0)
        advanceFrame(kSimTick, s, false);
}

void Simulator::advanceFrame(double dt, const Settings& s, bool advanceScenarioTime) {
    const double clampedDt = std::clamp(dt, 0.0, 0.05);
    uptimeS_ += clampedDt;
    simClock_ += std::chrono::duration_cast<TriggerCalibrationController::Clock::duration>(
        std::chrono::duration<double>(clampedDt));

    const auto* sc = findScenario(scenarioId_);
    const double duration = sc ? sc->durationS : 24.0;

    if (controlMode_ == SimControlMode::Scenario && advanceScenarioTime) {
        double prevTime = simTime_;
        simTime_ += clampedDt * speed_;
        if (simTime_ >= duration) {
            if (loop_) {
                simTime_ = std::fmod(simTime_, duration);
                if (simTime_ < prevTime) {
                    scenarioArmedThisCycle_ = false;
                    lastSimLogEvent_.clear();
                }
            } else {
                simTime_ = duration;
                playing_ = false;
            }
        }
    }

    SamplePose samplePose;
    if (controlMode_ == SimControlMode::Scenario) {
        samplePose = evaluateScenario(scenarioId_, simTime_);
    } else {
        samplePose.angleDeg = manual_.headAngleDeg;
        samplePose.x = manual_.headX;
        samplePose.y = manual_.headY;
        samplePose.z = manual_.headZ;
        samplePose.neckArc = manual_.neckArc;
        samplePose.leftHand = manual_.leftHandTracked;
        samplePose.rightHand = manual_.rightHandTracked;
        samplePose.handShiftX = manual_.handShiftX;
        samplePose.trackingLost = manual_.trackingLost;
        samplePose.pitchDeg = std::clamp((manual_.headY - 0.35) / 0.45, 0.0, 1.0) * 75.0;
        samplePose.triggers[0] = { manual_.leftHandTracked, manual_.leftTriggerTouch,
                                   manual_.leftTriggerClick, manual_.leftTriggerValue };
        samplePose.triggers[1] = { manual_.rightHandTracked, manual_.rightTriggerTouch,
                                   manual_.rightTriggerClick, manual_.rightTriggerValue };
    }
    lastTriggers_ = samplePose.triggers;

    if (samplePose.logPreparingArm && !scenarioArmedThisCycle_ && s.calAutoArmVrchatLog) {
        scenarioArmedThisCycle_ = true;
        lastSimLogEvent_ = "preparing (simulated)";
        triggerCal_.arm(simClock_, "vrchat_log", samplePose.triggers, s);
    }

    const double scale = s.heightM / 1.70;
    Input in = buildInputFromSample(samplePose, scale);
    const int handsMask = s.handsMask();
    for (int i = 0; i < 2; ++i) {
        if (!(handsMask & (1 << i)))
            in.hands[i].reset();
    }

    const bool upright = s.mode == TrackMode::Standing;
    const bool valid = !samplePose.trackingLost;

    auto calRes = triggerCal_.update(TriggerCalibrationController::UpdateContext {
        simClock_,
        s,
        samplePose.triggers,
        valid,
        true,
        !upright,
        false,
        true,
        "simulator-vrchat.log",
        lastSimLogEvent_,
    });

    Skeleton body { };
    Vec forward = solver_.bedDirection();
    Frame f { };

    if (valid) {
        if (wasLost_) {
            solver_.interrupt();
            recovery_.resume(last_);
        }
        wasLost_ = false;
        if (!upright) {
            body = solver_.step(in, clampedDt);
            forward = solver_.bedDirection();
        } else {
            body = calibrationPose(in, s.heightM);
            forward = horizontalForward(in);
        }
        if (calRes.justEnded && haveLast_)
            recovery_.resume(last_);
        if (calRes.holdActive && !upright) {
            if (auto calPose = triggerCal_.evaluateCalibrationPose(in, s)) {
                body = *calPose;
                forward = horizontalForward(in);
            }
        }
        for (size_t i = 0; i < 5; ++i)
            f.poses[i] = body.nodes[Waist + i];
        if (!calRes.holdActive)
            recovery_.apply(f, clampedDt);
        for (size_t i = 0; i < 5; ++i)
            body.nodes[Waist + i] = f.poses[i];

        if (haveLast_) {
            for (size_t i = 0; i < 5; ++i) {
                size_t group = i == 0 ? 0 : (i <= 2 ? 1 : 2);
                maxStep_[group] = std::max(maxStep_[group], length(f.poses[i].p - last_.poses[i].p));
            }
        }
        f.valid = 1;
        last_ = f;
        haveLast_ = true;
    } else {
        wasLost_ = true;
    }

    snapshot_ = TelemetrySnapshot { };
    snapshot_.source = "simulator";
    snapshot_.timestampMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::system_clock::now().time_since_epoch())
                                .count();
    snapshot_.uptimeS = uptimeS_;
    snapshot_.hz = clampedDt > 1e-6 ? 1.0 / clampedDt : 60.0;
    snapshot_.runtimeConnected = false;
    snapshot_.hmdConnected = true;
    snapshot_.hmdValid = valid;
    snapshot_.driverConnected = false;
    snapshot_.aligned = true;
    snapshot_.mode = upright ? "standing" : "tracking";
    snapshot_.solver = solver_.diagnostics();
    snapshot_.calibration = triggerCal_.status();
    snapshot_.posture = classifyPosture(valid, upright, snapshot_.solver, calRes.holdActive);
    snapshot_.recoveryActive = recovery_.active();
    snapshot_.recoveryProgress = recovery_.progressValue();
    snapshot_.universe = 0;
    snapshot_.overlayReference = overlayReference_;
    snapshot_.handsMask = handsMask;

    snapshot_.samples = 60;
    snapshot_.lostHead = valid ? 0 : 1;
    snapshot_.missingLeft = (handsMask & 1) && !in.hands[0] ? 1 : 0;
    snapshot_.missingRight = (handsMask & 2) && !in.hands[1] ? 1 : 0;
    snapshot_.unsent = 0;
    snapshot_.maxStepM = maxStep_;

    snapshot_.hasInput = valid;
    snapshot_.input = in;
    snapshot_.triggers = std::array<float, 2> { samplePose.triggers[0].value,
                                                samplePose.triggers[1].value };
    snapshot_.bed = bed_;
    snapshot_.footward = solver_.bedDirection();
    snapshot_.left = solver_.diagnostics().left;
    snapshot_.floorY = solver_.diagnostics().floorY;
    snapshot_.hasSkeleton = valid;
    snapshot_.skeleton = body;
    snapshot_.skeletonForward = forward;
    snapshot_.settings = s;
}

void Simulator::step(double dt, const Settings& s) {
    if (s != settings_)
        syncSettings(s);

    if (controlMode_ == SimControlMode::Scenario) {
        if (playing_) {
            advanceFrame(dt, s, true);
        } else if (stepRequested_) {
            stepRequested_ = false;
            advanceFrame(kSimTick, s, true);
        }
        return;
    }

    advanceFrame(dt, s, false);
}

void Simulator::applyControl(const JsonValue& req, const Settings& s) {
    if (!req.isObject())
        throw std::invalid_argument("Simulator control payload must be a JSON object");

    if (const auto* cm = req.find("control_mode")) {
        if (!cm->isString())
            throw std::invalid_argument("control_mode must be a string");
        if (cm->asString() == "scenario") {
            controlMode_ = SimControlMode::Scenario;
        } else if (cm->asString() == "manual") {
            controlMode_ = SimControlMode::Manual;
        } else {
            throw std::invalid_argument("Invalid control_mode: " + cm->asString());
        }
    }

    if (const auto* scId = req.find("scenario_id")) {
        if (!scId->isString() || !findScenario(scId->asString()))
            throw std::invalid_argument("Unknown scenario_id");
        if (scenarioId_ != scId->asString()) {
            scenarioId_ = scId->asString();
            controlMode_ = SimControlMode::Scenario;
            resetSimulation(s);
            advanceFrame(kSimTick, s, false);
        }
    }

    if (const auto* lp = req.find("loop")) {
        if (!lp->isBool())
            throw std::invalid_argument("loop must be a boolean");
        loop_ = lp->asBool();
    }

    if (const auto* sp = req.find("speed")) {
        if (!sp->isNumber() || !std::isfinite(sp->asNumber()) || sp->asNumber() < 0.1
            || sp->asNumber() > 4.0)
            throw std::invalid_argument("speed must be between 0.1 and 4.0");
        speed_ = sp->asNumber();
    }

    if (const auto* man = req.find("manual")) {
        if (!man->isObject())
            throw std::invalid_argument("manual must be a JSON object");
        auto num = [&](const char* k, double lo, double hi, double& dst) {
            if (const auto* v = man->find(k)) {
                if (!v->isNumber() || !std::isfinite(v->asNumber()))
                    throw std::invalid_argument(std::string("Invalid number for ") + k);
                dst = std::clamp(v->asNumber(), lo, hi);
            }
        };
        auto flag = [&](const char* k, bool& dst) {
            if (const auto* v = man->find(k)) {
                if (!v->isBool())
                    throw std::invalid_argument(std::string("Expected boolean for ") + k);
                dst = v->asBool();
            }
        };
        num("head_angle_deg", -110.0, 110.0, manual_.headAngleDeg);
        num("head_x", -0.45, 0.45, manual_.headX);
        num("head_y", 0.05, 1.30, manual_.headY);
        num("head_z", -0.30, 0.90, manual_.headZ);
        num("hand_shift_x", -0.30, 0.30, manual_.handShiftX);
        flag("neck_arc", manual_.neckArc);
        flag("left_hand_tracked", manual_.leftHandTracked);
        flag("right_hand_tracked", manual_.rightHandTracked);
        flag("tracking_lost", manual_.trackingLost);
        double ltVal = manual_.leftTriggerValue;
        double rtVal = manual_.rightTriggerValue;
        num("left_trigger_value", 0.0, 1.0, ltVal);
        num("right_trigger_value", 0.0, 1.0, rtVal);
        manual_.leftTriggerValue = static_cast<float>(ltVal);
        manual_.rightTriggerValue = static_cast<float>(rtVal);
        flag("left_trigger_touch", manual_.leftTriggerTouch);
        flag("left_trigger_click", manual_.leftTriggerClick);
        flag("right_trigger_touch", manual_.rightTriggerTouch);
        flag("right_trigger_click", manual_.rightTriggerClick);
        if (controlMode_ == SimControlMode::Manual)
            advanceFrame(kSimTick, s, false);
    }

    if (const auto* seek = req.find("seek_s")) {
        if (!seek->isNumber() || !std::isfinite(seek->asNumber()))
            throw std::invalid_argument("seek_s must be a number");
        controlMode_ = SimControlMode::Scenario;
        seekScenario(seek->asNumber(), s);
    }

    if (const auto* act = req.find("action")) {
        if (!act->isString())
            throw std::invalid_argument("action must be a string");
        const auto& a = act->asString();
        if (a == "play") {
            playing_ = true;
        } else if (a == "pause") {
            playing_ = false;
        } else if (a == "toggle_play") {
            playing_ = !playing_;
        } else if (a == "step") {
            playing_ = false;
            if (controlMode_ == SimControlMode::Scenario)
                stepRequested_ = true;
            advanceFrame(kSimTick, s, controlMode_ == SimControlMode::Scenario);
            stepRequested_ = false;
        } else if (a == "reset") {
            resetSimulation(s);
            advanceFrame(kSimTick, s, false);
        } else {
            throw std::invalid_argument("Unknown simulator action: " + a);
        }
    }
}

JsonValue Simulator::stateToJson() const {
    const auto* sc = findScenario(scenarioId_);
    double duration = sc ? sc->durationS : 24.0;

    JsonValue root = JsonValue::object();
    root.set("control_mode",
             JsonValue(controlMode_ == SimControlMode::Scenario ? "scenario" : "manual"));
    root.set("scenario_id", JsonValue(scenarioId_));
    root.set("playing", JsonValue(playing_));
    root.set("loop", JsonValue(loop_));
    root.set("speed", JsonValue(speed_));
    root.set("time_s", JsonValue(simTime_));
    root.set("duration_s", JsonValue(duration));

    JsonValue::Array scenariosArr;
    for (const auto& item : simulatorScenarios()) {
        JsonValue s = JsonValue::object();
        s.set("id", JsonValue(item.id));
        s.set("label", JsonValue(item.label));
        s.set("duration_s", JsonValue(item.durationS));
        s.set("description", JsonValue(item.description));
        scenariosArr.push_back(std::move(s));
    }
    root.set("scenarios", JsonValue(std::move(scenariosArr)));

    JsonValue man = JsonValue::object();
    man.set("head_angle_deg", JsonValue(manual_.headAngleDeg));
    man.set("head_x", JsonValue(manual_.headX));
    man.set("head_y", JsonValue(manual_.headY));
    man.set("head_z", JsonValue(manual_.headZ));
    man.set("neck_arc", JsonValue(manual_.neckArc));
    man.set("left_hand_tracked", JsonValue(manual_.leftHandTracked));
    man.set("right_hand_tracked", JsonValue(manual_.rightHandTracked));
    man.set("hand_shift_x", JsonValue(manual_.handShiftX));
    man.set("tracking_lost", JsonValue(manual_.trackingLost));
    man.set("left_trigger_touch", JsonValue(manual_.leftTriggerTouch));
    man.set("left_trigger_value", JsonValue(manual_.leftTriggerValue));
    man.set("left_trigger_click", JsonValue(manual_.leftTriggerClick));
    man.set("right_trigger_touch", JsonValue(manual_.rightTriggerTouch));
    man.set("right_trigger_value", JsonValue(manual_.rightTriggerValue));
    man.set("right_trigger_click", JsonValue(manual_.rightTriggerClick));
    root.set("manual", std::move(man));

    return root;
}

JsonValue Simulator::applyCalibrationAction(const JsonValue& req, const Settings& s,
                                            const std::filesystem::path& dir) {
    if (!req.isObject())
        throw std::invalid_argument("Calibration action payload must be a JSON object");
    const auto* act = req.find("action");
    if (!act || !act->isString())
        throw std::invalid_argument("Missing calibration action");

    JsonValue resp = JsonValue::object();
    const auto& a = act->asString();
    if (a == "arm") {
        bool armed = triggerCal_.arm(simClock_, "manual", lastTriggers_, s);
        resp.set("ok", JsonValue(armed));
        if (!armed)
            resp.set("error", JsonValue("Cannot arm while disabled or already holding"));
    } else if (a == "simulate_vrchat_log") {
        lastSimLogEvent_ = "preparing (simulated)";
        bool armed = triggerCal_.arm(simClock_, "vrchat_log", lastTriggers_, s);
        resp.set("ok", JsonValue(armed));
        if (!armed)
            resp.set("error", JsonValue("Cannot arm from simulated log while disabled or holding"));
    } else if (a == "cancel") {
        bool wasHolding = triggerCal_.isHolding();
        triggerCal_.cancel(simClock_, "cancelled_manual");
        if (wasHolding && haveLast_)
            recovery_.resume(last_);
        resp.set("ok", JsonValue(true));
    } else if (a == "capture_pose") {
        if (!snapshot_.hasInput || !snapshot_.hasSkeleton)
            throw std::invalid_argument("Cannot capture pose while HMD tracking is invalid");
        auto tpl = captureCalibrationPoseTemplate(snapshot_.input, snapshot_.skeleton);
        saveCalibrationPoseTemplate(tpl, dir);
        triggerCal_.setTemplate(tpl);
        resp.set("ok", JsonValue(true));
    } else if (a == "clear_pose") {
        deleteCalibrationPoseTemplate(dir);
        triggerCal_.setTemplate(std::nullopt);
        resp.set("ok", JsonValue(true));
    } else {
        throw std::invalid_argument("Unknown calibration action: " + a);
    }

    advanceFrame(0.0, s, false);
    resp.set("calibration", triggerCalStatusToJson(triggerCal_.status()));
    return resp;
}

}

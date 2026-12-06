#include "simulator.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace poya;

namespace {

constexpr double kTick = 1.0 / 60.0;

void check(bool cond, const char* msg) {
    if (!cond)
        throw std::runtime_error(msg);
}

void checkValidSkeleton(const TelemetrySnapshot& snap) {
    check(snap.hasSkeleton, "expected skeleton when HMD valid");
    for (const Pose& node : snap.skeleton.nodes) {
        check(finite(node.p), "finite joint position");
        double n = node.q.w * node.q.w + node.q.x * node.q.x + node.q.y * node.q.y
            + node.q.z * node.q.z;
        check(std::abs(n - 1.0) < 1e-5, "unit quaternion");
    }
}

void testAllScenarios() {
    Settings s;
    s.rollMode = RollMode::Shift;
    Simulator sim(s);

    for (const auto& sc : simulatorScenarios()) {
        JsonValue ctrl = JsonValue::object();
        ctrl.set("scenario_id", JsonValue(sc.id));
        ctrl.set("loop", JsonValue(false));
        ctrl.set("action", JsonValue("play"));
        sim.applyControl(ctrl, s);

        const int totalSteps = static_cast<int>(std::ceil((sc.durationS + 0.5) / kTick));
        bool sawLeftSide = false;
        bool sawRightSide = false;
        bool sawSitting = false;
        bool sawLost = false;
        bool sawRecovery = false;
        bool sawRecoveryDone = false;

        for (int i = 0; i < totalSteps; ++i) {
            sim.step(kTick, s);
            const auto& snap = sim.snapshot();
            if (snap.hmdValid) {
                checkValidSkeleton(snap);
                if (snap.posture == "left_side")
                    sawLeftSide = true;
                if (snap.posture == "right_side")
                    sawRightSide = true;
                if (snap.posture == "sitting")
                    sawSitting = true;
                if (sawLost && snap.recoveryActive)
                    sawRecovery = true;
                if (sawRecovery && !snap.recoveryActive && snap.recoveryProgress >= 1.0)
                    sawRecoveryDone = true;
            } else {
                sawLost = true;
                check(snap.posture == "lost", "lost posture reported during gap");
            }

            if (sc.id == "face_turn" && snap.solver) {
                check(std::abs(snap.solver->roll) < 0.02, "face_turn does not trigger roll");
            }
            if (sc.id == "pillow_lift" && snap.solver) {
                check(!snap.solver->sitting && snap.solver->sit < 0.05,
                      "pillow_lift does not trigger sitting");
            }
        }

        if (sc.id == "roll_left" || sc.id == "demo_cycle")
            check(sawLeftSide, "left roll reached");
        if (sc.id == "roll_right" || sc.id == "demo_cycle")
            check(sawRightSide, "right roll reached");
        if (sc.id == "long_sitting" || sc.id == "demo_cycle")
            check(sawSitting, "sitting reached");
        if (sc.id == "tracking_loss" || sc.id == "demo_cycle")
            check(sawLost && sawRecovery && sawRecoveryDone, "tracking loss and recovery verified");
    }

    // Verify long_sitting hysteresis midpoint (~7.5s) and final supine (~11.5s)
    JsonValue seekMid = JsonValue::object();
    seekMid.set("scenario_id", JsonValue("long_sitting"));
    seekMid.set("action", JsonValue("pause"));
    seekMid.set("seek_s", JsonValue(7.5));
    sim.applyControl(seekMid, s);
    check(sim.snapshot().solver && sim.snapshot().solver->sitting,
          "hysteresis holds sitting at y=0.38m");

    JsonValue seekEnd = JsonValue::object();
    seekEnd.set("seek_s", JsonValue(11.5));
    sim.applyControl(seekEnd, s);
    check(sim.snapshot().solver && !sim.snapshot().solver->sitting && sim.snapshot().solver->sit < 0.05,
          "long_sitting returns to lying below exit threshold");
}

void testManualAndLiveSettingsSync() {
    Settings s;
    Simulator sim(s);

    JsonValue manualReq = JsonValue::object();
    manualReq.set("control_mode", JsonValue("manual"));
    JsonValue man = JsonValue::object();
    man.set("head_angle_deg", JsonValue(80.0));
    man.set("head_x", JsonValue(0.13));
    man.set("head_y", JsonValue(0.18));
    man.set("hand_shift_x", JsonValue(0.08));
    manualReq.set("manual", std::move(man));
    sim.applyControl(manualReq, s);

    for (int i = 0; i < 90; ++i)
        sim.step(kTick, s);
    check(sim.snapshot().posture == "left_side"
              && sim.snapshot().skeleton.nodes[RightKnee].p.y
                  > sim.snapshot().skeleton.nodes[LeftKnee].p.y + 0.05,
          "manual mode left side roll");

    // Live curl update
    s.curl = 0.85;
    sim.step(kTick, s);
    check(sim.snapshot().bed && std::abs(sim.snapshot().bed->curl - 0.85) < 1e-9,
          "curl updates live");

    // Hands off masks input hands
    s.hands = HandsMode::Off;
    sim.step(kTick, s);
    check(!sim.snapshot().input.hands[0] && !sim.snapshot().input.hands[1],
          "hands=off masks simulated controllers");

    // Standing calibration mode
    s.mode = TrackMode::Standing;
    sim.step(kTick, s);
    check(sim.snapshot().posture == "calibration" && sim.snapshot().mode == "standing",
          "standing mode switches simulator to calibration pose");

    // Recalibrate height resets bed height cleanly
    s.mode = TrackMode::Tracking;
    s.heightM = 1.85;
    s.seatedEyeHeightM = 0.87;
    sim.step(kTick, s);
    check(sim.snapshot().bed && std::abs(sim.snapshot().bed->height - 1.85) < 1e-9,
          "body height change updates simulator bed");
}

}

int main() {
    try {
        testAllScenarios();
        testManualAndLiveSettingsSync();
        std::cout << "All 7 simulator scenarios, manual control and settings sync passed.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}

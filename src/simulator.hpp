#pragma once

#include "recovery.hpp"
#include "telemetry.hpp"
#include <string>
#include <string_view>
#include <vector>

namespace poya {

enum class SimControlMode { Scenario, Manual };

struct SimManualInput {
    double headAngleDeg { 0.0 };
    double headX { 0.0 };
    double headY { 0.18 };
    double headZ { 0.0 };
    bool neckArc { false };
    bool leftHandTracked { true };
    bool rightHandTracked { true };
    double handShiftX { 0.0 };
    bool trackingLost { false };
    bool leftTriggerTouch { false };
    float leftTriggerValue { 0.0f };
    bool leftTriggerClick { false };
    bool rightTriggerTouch { false };
    float rightTriggerValue { 0.0f };
    bool rightTriggerClick { false };
};

struct ScenarioInfo {
    std::string_view id;
    std::string_view label;
    double durationS;
    std::string_view description;
};

const std::vector<ScenarioInfo>& simulatorScenarios();

class Simulator {
public:
    explicit Simulator(const Settings& initialSettings = Settings { });

    void syncSettings(const Settings& s);
    void syncTemplate(const std::filesystem::path& dir);
    void step(double dt, const Settings& s);
    void applyControl(const JsonValue& request, const Settings& s);
    JsonValue applyCalibrationAction(const JsonValue& request, const Settings& s,
                                     const std::filesystem::path& dir);

    const TelemetrySnapshot& snapshot() const { return snapshot_; }
    JsonValue stateToJson() const;
    const TriggerCalibrationController& triggerCalibration() const { return triggerCal_; }

    SimControlMode controlMode() const { return controlMode_; }
    const std::string& scenarioId() const { return scenarioId_; }
    bool playing() const { return playing_; }
    double timeS() const { return simTime_; }

private:
    Settings settings_ { };
    Bed bed_ { };
    Solver solver_;
    Recovery recovery_;
    Frame last_ { };
    bool haveLast_ { false };
    bool wasLost_ { false };
    uint64_t overlayReference_ { 1 };
    double uptimeS_ { 0.0 };
    std::array<double, 3> maxStep_ { };

    SimControlMode controlMode_ { SimControlMode::Scenario };
    std::string scenarioId_ { "demo_cycle" };
    bool playing_ { true };
    bool loop_ { true };
    double speed_ { 1.0 };
    double simTime_ { 0.0 };
    bool stepRequested_ { false };
    SimManualInput manual_ { };

    TriggerCalibrationController triggerCal_;
    TriggerCalibrationController::Clock::time_point simClock_ { };
    TriggerPair lastTriggers_ { };
    bool scenarioArmedThisCycle_ { false };
    std::string lastSimLogEvent_;

    TelemetrySnapshot snapshot_ { };

    void resetSimulation(const Settings& s);
    void advanceFrame(double dt, const Settings& s, bool advanceScenarioTime);
    void seekScenario(double targetTimeS, const Settings& s);
};

}

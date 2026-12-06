#pragma once

#include "settings.hpp"
#include "wire.hpp"
#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace poya {

struct ControllerTrigger {
    bool connected { false };
    bool touched { false };
    bool clicked { false };
    float value { 0.0f };

    bool operator==(const ControllerTrigger&) const = default;
};

using TriggerPair = std::array<ControllerTrigger, 2>;

struct CalibrationPoseTemplate {
    std::array<Pose, 5> localPoses { };
    int64_t savedAtMs { 0 };

    bool valid() const;
};

std::filesystem::path calibrationPosePath(const std::filesystem::path& dir = configDir());
CalibrationPoseTemplate captureCalibrationPoseTemplate(const Input& in, const Skeleton& body);
Skeleton evaluateCalibrationPoseTemplate(const CalibrationPoseTemplate& tpl, const Input& in);
std::optional<CalibrationPoseTemplate> loadCalibrationPoseTemplate(
    const std::filesystem::path& dir = configDir());
void saveCalibrationPoseTemplate(const CalibrationPoseTemplate& tpl,
                                 const std::filesystem::path& dir = configDir());
bool deleteCalibrationPoseTemplate(const std::filesystem::path& dir = configDir());

bool evaluateTriggerHoldInput(const TriggerPair& triggers, const Settings& settings);

enum class CalHoldState { Idle, Armed, Holding, ReleaseGrace };
std::string_view calHoldStateName(CalHoldState state);

struct CalTransitionEvent {
    int64_t timestampMs { 0 };
    std::string fromState;
    std::string toState;
    std::string reason;
};

struct TriggerCalStatus {
    CalHoldState state { CalHoldState::Idle };
    bool holdOutputActive { false };
    bool poseAvailable { false };
    bool templateLoaded { false };
    int64_t templateSavedAtMs { 0 };
    bool holdInputActive { false };
    bool waitingForRelease { false };
    bool lockedUntilRelease { false };
    std::string armReason;
    std::string lastTransitionReason;
    double armRemainingS { 0.0 };
    double holdElapsedS { 0.0 };
    double holdRemainingS { 0.0 };
    double graceRemainingMs { 0.0 };
    TriggerPair triggers { };
    bool vrchatActive { false };
    std::string vrchatLogFile;
    std::string lastVrchatLogEvent;
    std::vector<CalTransitionEvent> events;
};

JsonValue triggerCalStatusToJson(const TriggerCalStatus& status);

class TriggerCalibrationController {
public:
    using Clock = std::chrono::steady_clock;

    struct UpdateContext {
        Clock::time_point now { };
        Settings settings { };
        TriggerPair triggers { };
        bool hmdValid { false };
        bool outputReady { true };
        bool eligibleForPoseHold { true };
        bool vrchatSessionReset { false };
        bool vrchatActive { false };
        std::string vrchatLogFile;
        std::string lastVrchatLogEvent;
    };

    struct UpdateResult {
        bool holdActive { false };
        bool justStarted { false };
        bool justEnded { false };
        std::optional<std::string> transitionLog;
    };

    void setTemplate(std::optional<CalibrationPoseTemplate> tpl);
    const std::optional<CalibrationPoseTemplate>& poseTemplate() const { return template_; }
    bool isPoseAvailable(const Settings& settings) const;

    bool arm(Clock::time_point now, std::string_view reason, const TriggerPair& currentTriggers,
             const Settings& settings);
    bool cancel(Clock::time_point now, std::string_view reason);

    UpdateResult update(const UpdateContext& ctx);
    std::optional<Skeleton> evaluateCalibrationPose(const Input& in, const Settings& settings) const;

    CalHoldState state() const { return state_; }
    bool isHolding() const {
        return state_ == CalHoldState::Holding || state_ == CalHoldState::ReleaseGrace;
    }
    const TriggerCalStatus& status() const { return status_; }

private:
    CalHoldState state_ { CalHoldState::Idle };
    std::optional<CalibrationPoseTemplate> template_;
    bool waitingForRelease_ { false };
    bool lockedUntilRelease_ { false };
    std::string armReason_;
    std::string lastTransitionReason_;
    Clock::time_point armExpiresAt_ { };
    Clock::time_point holdStartedAt_ { };
    Clock::time_point graceStartedAt_ { };
    std::vector<CalTransitionEvent> events_;
    TriggerCalStatus status_ { };

    void recordTransition(CalHoldState next, std::string_view reason,
                          std::optional<std::string>& logOut);
};

}

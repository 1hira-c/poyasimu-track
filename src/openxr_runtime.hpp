#pragma once

#include "osc.hpp"
#include "solver.hpp"
#include "trigger_cal.hpp"
#include <array>
#include <optional>
#include <string>

namespace poya {

struct SpaceShift {
    Vec translation { };
    Quat rotation { 1, 0, 0, 0 };
};

struct RuntimeObservation {
    Input input { };
    bool connected { false };
    bool valid { false };
    std::optional<std::array<float, 2>> triggers;
    TriggerPair triggerState { };
    bool actionInputFocused { false };
};

#ifdef POYASIMU_HAVE_OPENXR

class OpenXrRuntime {
public:
    OpenXrRuntime();
    ~OpenXrRuntime();
    OpenXrRuntime(const OpenXrRuntime&) = delete;
    OpenXrRuntime& operator=(const OpenXrRuntime&) = delete;

    bool active();
    bool spaceChanged() const { return spaceChanged_; }
    std::optional<SpaceShift> takeSpaceShift();
    const std::string& runtimeName() const { return runtimeName_; }
    const std::string& referenceSpaceName() const { return refSpaceName_; }

    RuntimeObservation sample(int handsMask, bool aligning, bool readTriggerHold,
                              const OscGestureFallback& oscFallback);

private:
    struct Impl;
    Impl* impl_ { nullptr };
    bool spaceChanged_ { false };
    std::optional<SpaceShift> pendingShift_;
    std::string runtimeName_;
    std::string refSpaceName_;
};

#endif

}

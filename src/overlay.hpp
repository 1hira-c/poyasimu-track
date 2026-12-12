#pragma once

#include "wire.hpp"

namespace poya {
class SkeletonOverlay {
public:
    SkeletonOverlay();
    explicit SkeletonOverlay(Endpoint endpoint) : endpoint(endpoint) { }
    ~SkeletonOverlay();
    SkeletonOverlay(const SkeletonOverlay&) = delete;
    SkeletonOverlay& operator=(const SkeletonOverlay&) = delete;

    void update(const Skeleton* body, Vec forward, uint64_t reference,
                std::chrono::steady_clock::time_point now);

private:
    enum class State { Frame, ClearPending, ClearSent };
    Endpoint endpoint;
    SocketHandle peer = kInvalidSocket;
    State state = State::Frame;
    std::chrono::steady_clock::time_point retryAt { }, ackBy { };
    void disconnect();
};
}

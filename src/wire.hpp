#pragma once

#include "solver.hpp"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace poya {
inline constexpr std::array<const char*, 5> roles {
    "waist", "left_knee", "right_knee", "left_foot", "right_foot"
};
struct Frame {
    uint32_t version { 1 };
    uint32_t valid { };
    int64_t sampleNs { };
    uint64_t universe { };
    std::array<Pose, 5> poses { };
};
static_assert(sizeof(Frame) == 304);
inline int64_t monotonicNs() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}
struct Endpoint {
    sockaddr_un addr { };
    socklen_t length { };
    Endpoint() : Endpoint("poyasimu-track-v1." + std::to_string(getuid())) { }
    explicit Endpoint(std::string_view name) {
        addr.sun_family = AF_UNIX;
        if (name.size() > sizeof(addr.sun_path) - 1)
            throw std::length_error("Abstract socket name too long");
        std::memcpy(addr.sun_path + 1, name.data(), name.size());
        length = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size());
    }
};
inline bool usable(const Frame& f, int64_t now) {
    if (f.version != 1 || f.valid > 1 || f.sampleNs <= 0 || f.sampleNs > now
        || f.sampleNs < now - 300'000'000)
        return false;
    for (const auto& p : f.poses) {
        double n = p.q.w * p.q.w + p.q.x * p.q.x + p.q.y * p.q.y + p.q.z * p.q.z;
        if (!finite(p.p) || !(n > 0.99 && n < 1.01))
            return false;
    }
    return true;
}
}

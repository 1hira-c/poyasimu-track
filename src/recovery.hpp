#pragma once
#include "wire.hpp"
#include <algorithm>

namespace poya {
inline Quat blendRotation(Quat a, Quat b, double k) {
    if (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0)
        b = { -b.w, -b.x, -b.y, -b.z };
    Quat q {
        a.w + (b.w - a.w) * k, a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k, a.z + (b.z - a.z) * k
    };
    const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return { q.w / norm, q.x / norm, q.y / norm, q.z / norm };
}
class Recovery {
public:
    void resume(const Frame& last) {
        start = last.poses;
        progress = last.valid ? 0 : 1;
    }
    void apply(Frame& frame, double dt) {
        if (progress >= 1)
            return;
        progress = std::min(1., progress + std::clamp(dt, 0., .05) / .65);
        double k = progress * progress * (3 - 2 * progress);
        for (size_t i = 0; i < start.size(); ++i) {
            auto& target = frame.poses[i];
            target = { blend(start[i].p, target.p, k), blendRotation(start[i].q, target.q, k) };
        }
    }
    double progressValue() const { return progress; }
    bool active() const { return progress < 1.0; }

private:
    std::array<Pose, 5> start { };
    double progress = 1;
};
}

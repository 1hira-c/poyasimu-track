#pragma once

#include <array>
#include <cmath>
#include <optional>

namespace poya {
struct Vec {
    double x { }, y { }, z { };
    Vec operator+(Vec b) const { return { x + b.x, y + b.y, z + b.z }; }
    Vec operator-(Vec b) const { return { x - b.x, y - b.y, z - b.z }; }
    Vec operator*(double k) const { return { x * k, y * k, z * k }; }
};
inline double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec cross(Vec a, Vec b) {
    return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}
inline double length(Vec a) { return std::sqrt(dot(a, a)); }
inline Vec unit(Vec v, Vec fallback) {
    double n = length(v);
    return n > 1e-8 ? v * (1 / n) : fallback;
}
inline Vec blend(Vec a, Vec b, double k) { return a + (b - a) * k; }
inline Vec flat(Vec v) { return { v.x, 0, v.z }; }
inline bool finite(Vec v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
inline constexpr Vec up { 0, 1, 0 };
struct Quat {
    double w { 1 }, x { }, y { }, z { };
};
inline bool finite(Quat q) {
    return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}
inline double normSquared(Quat q) { return q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z; }
inline Quat conjugate(Quat q) { return { q.w, -q.x, -q.y, -q.z }; }
inline Quat normalize(Quat q) {
    double n = std::sqrt(normSquared(q));
    return n > 1e-12 ? Quat { q.w / n, q.x / n, q.y / n, q.z / n } : Quat { 1, 0, 0, 0 };
}
inline Vec rotate(Quat q, Vec v) {
    Vec u { q.x, q.y, q.z };
    Vec t = cross(u, v) * 2.0;
    return v + t * q.w + cross(u, t);
}
Quat orientation(Vec localUp, Vec forward);
Quat multiply(Quat a, Quat b);
struct Pose {
    Vec p;
    Quat q;
};
struct Bed {
    double height { 1.70 }, curl { 0.45 };
    Vec pillow { }, toe { };
    double seatedEyeHeight { }; // Zero uses the original stature-based sitting thresholds.
    bool valid() const;
};
struct Input {
    Vec head, headRight, forward;
    std::array<std::optional<Vec>, 2> hands { };
};
enum Node { Head, Chest, Waist, LeftKnee, RightKnee, LeftFoot, RightFoot, Count };
struct Skeleton {
    std::array<Pose, Count> nodes { };
    double roll { }, sit { };
};
struct BodySize {
    double height { 1.70 }, seatedEyeHeight { 0.80 };
    bool operator==(const BodySize&) const = default;
};
struct SolverDiagnostics {
    bool initialized { false };
    double floorY { };
    double seatedHeight { };
    double normalizedHeadHeight { };
    double lateralX { };
    double anchorX { };
    double headRollAngle { };
    double minimumShift { };
    double evidence { };
    int side { };
    int observedSide { };
    int candidateSide { };
    bool sitting { };
    bool handSupports { };
    double roll { };
    double kneeRoll { };
    double ankleRoll { };
    double sit { };
    Vec pivot { };
    Vec hipBase { };
    Vec footward { };
    Vec left { };
    Bed bed { };
};
class SeatedAlignment {
public:
    std::optional<Bed> capture(const Input& input, std::optional<std::array<float, 2>> triggers,
                               BodySize size, double curl);
private:
    bool released = false;
};
Vec horizontalForward(const Input& input);
Skeleton calibrationPose(const Input& input, double height);

class Solver {
public:
    explicit Solver(Bed b);
    const Skeleton& step(const Input& input, double dt);
    Vec bedDirection() const { return footward; }
    const Bed& bedInfo() const { return bed; }
    double curl() const { return bed.curl; }
    const SolverDiagnostics& diagnostics() const { return diag; }
    void setCurl(double value) {
        if (value >= 0 && value <= 1) {
            bed.curl = value;
            diag.bed.curl = value;
        }
    }
    void setRollFollowAngle(bool enabled) { rollFollowAngle = enabled; }
    bool rollFollowsAngle() const { return rollFollowAngle; }
    void setFlexibleSpine(bool enabled) { flexibleSpine = enabled; }
    bool flexibleSpineEnabled() const { return flexibleSpine; }
    // Start new evidence windows after a lost sample, keeping all contact points.
    void interrupt();
    // Follow a playspace translation/yaw offset (e.g. WayVR space drag) without resetting alignment.
    void relocateSpace(Vec translation, Quat rotation);

private:
    Bed bed;
    Vec footward, left, hipBase { };
    double scale, anchorX { }, evidence { }, kneeRoll { }, ankleRoll { }, seatedYaw { }, rollVel { };
    int side { }, candidate { };
    bool started { }, sitting { }, resetEvidence { }, rollFollowAngle { }, flexibleSpine { true };
    std::array<std::optional<Vec>, 2> handAnchors { };
    Skeleton body { };
    SolverDiagnostics diag { };
};
}

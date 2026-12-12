#include "solver.hpp"
#include <algorithm>
#include <numbers>
#include <stdexcept>

namespace poya {
namespace {
    constexpr double halfPi = std::numbers::pi / 2;
    double ease(double t) {
        t = std::clamp(t, 0., 1.);
        return t * t * (3 - 2 * t);
    }
    double response(double dt, double tau) { return -std::expm1(-dt / tau); }
    Vec limitStep(Vec previous, Vec target, double distance) {
        Vec d = target - previous;
        return previous + d * std::min(1., distance / std::max(1e-9, length(d)));
    }
    // The middle joint on a two-link chain. bend selects one of the possible planes.
    Vec middle(Vec start, Vec end, double a, double b, Vec bend) {
        Vec line = unit(end - start, { 0, 0, 1 });
        double reach = std::clamp(length(end - start), std::abs(a - b) + 1e-5, a + b - 1e-5);
        double along = (a * a - b * b + reach * reach) / (2 * reach);
        Vec normal = unit(bend - line * dot(bend, line), unit(cross(line, { 1, 0, 0 }), up));
        return start + line * along + normal * std::sqrt(std::max(0., a * a - along * along));
    }
}
bool Bed::valid() const {
    return height >= 0.7 && height <= 2.6 && curl >= 0 && curl <= 1 && finite(pillow) && finite(toe)
        && seatedEyeHeight >= 0 && seatedEyeHeight < height
        && length(flat(toe - pillow)) >= 0.25 && std::abs(pillow.y - toe.y) < 0.20;
}
std::optional<Bed> SeatedAlignment::capture(const Input& in, std::optional<std::array<float, 2>> triggers,
                                            BodySize size, double curl) {
    if (!triggers || !in.hands[0] || !in.hands[1]) {
        released = false;
        return {};
    }
    auto [leftTrigger, rightTrigger] = *triggers;
    if (leftTrigger <= 0.2f && rightTrigger <= 0.2f)
        released = true;
    if (!(leftTrigger >= 0.8f && rightTrigger >= 0.8f) || !released)
        return {};
    // Consume the press even in a T-pose. Moving forward with the buttons held is not a new press.
    released = false;
    Vec left = flat(*in.hands[0] - in.head), right = flat(*in.hands[1] - in.head);
    Vec direction = unit(left + right, {});
    const double reach = size.height * 0.15;
    if (dot(left, right) <= 0 || dot(direction, horizontalForward(in)) < 0.5
        || dot(left, direction) < reach || dot(right, direction) < reach)
        return {};
    Vec seat = in.head - up * size.seatedEyeHeight;
    return Bed { size.height, curl, seat, seat + direction, size.seatedEyeHeight };
}
Quat multiply(Quat a, Quat b) {
    return { a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
             a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
             a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
             a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w };
}
Quat orientation(Vec localUp, Vec forward) {
    Vec y = unit(localUp, up),
        x = unit(cross(forward, y), unit(cross({ 0, 0, -1 }, y), { 1, 0, 0 }));
    Vec z = cross(x, y);
    // Columns are the local right, up and back axes in SteamVR's right-handed space.
    const double trace = x.x + y.y + z.z;
    if (trace > 0) {
        double s = 2 * std::sqrt(1 + trace);
        return { s / 4, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s };
    }
    if (x.x >= y.y && x.x >= z.z) {
        double s = 2 * std::sqrt(1 + x.x - y.y - z.z);
        return { (y.z - z.y) / s, s / 4, (y.x + x.y) / s, (z.x + x.z) / s };
    }
    if (y.y >= z.z) {
        double s = 2 * std::sqrt(1 + y.y - x.x - z.z);
        return { (z.x - x.z) / s, (y.x + x.y) / s, s / 4, (z.y + y.z) / s };
    }
    double s = 2 * std::sqrt(1 + z.z - x.x - y.y);
    return { (x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, s / 4 };
}
Solver::Solver(Bed b)
    : bed(b)
    , footward(unit(flat(b.toe - b.pillow), { 0, 0, 1 }))
    , left(cross(up, footward))
    , scale(b.height / 1.70) {
    if (!bed.valid())
        throw std::invalid_argument("Invalid mattress calibration or body settings");
    diag.floorY = (bed.pillow.y + bed.toe.y) * 0.5;
    diag.seatedHeight = bed.seatedEyeHeight > 0 ? bed.seatedEyeHeight : 0.80 * scale;
    diag.footward = footward;
    diag.left = left;
    diag.bed = bed;
}
void Solver::interrupt() {
    evidence = 0;
    candidate = side;
    rollVel = 0;
    resetEvidence = true;
    diag.evidence = evidence;
    diag.candidateSide = candidate;
}
void Solver::relocateSpace(Vec translation, Quat rotation) {
    if (!finite(translation) || !finite(rotation))
        return;
    rotation = normalize(rotation);
    auto movePoint = [&](Vec p) { return translation + rotate(rotation, p); };
    bed.pillow = movePoint(bed.pillow);
    bed.toe = movePoint(bed.toe);
    bed.toe.y = bed.pillow.y;
    footward = unit(flat(bed.toe - bed.pillow), footward);
    left = cross(up, footward);
    hipBase = movePoint(hipBase);
    for (auto& h : handAnchors) {
        if (h)
            h = movePoint(*h);
    }
    for (auto& node : body.nodes) {
        node.p = movePoint(node.p);
        node.q = normalize(multiply(rotation, node.q));
    }
    diag.floorY = (bed.pillow.y + bed.toe.y) * 0.5;
    diag.footward = footward;
    diag.left = left;
    diag.bed = bed;
    diag.hipBase = hipBase;
    diag.pivot = movePoint(diag.pivot);
}

const Skeleton& Solver::step(const Input& in, double elapsed) {
    const double dt = std::clamp(elapsed, 0., 0.05);
    const double floor = (bed.pillow.y + bed.toe.y) * 0.5;
    const double seatedHeight = bed.seatedEyeHeight > 0 ? bed.seatedEyeHeight : 0.80 * scale;
    const double h = (in.head.y - floor) * 0.80 / seatedHeight;
    // The headset sits forward of the neck. Looking sideways moves its tracking
    // origin in an arc even with both shoulders planted on the mattress.
    const Vec pivot = in.head - in.forward * (0.075 * scale);
    const double x = dot(pivot - bed.pillow, left);
    const double angle = std::atan2(in.headRight.y, -dot(in.headRight, left));
    const bool first = !started;
    if (first) {
        started = true;
        anchorX = x;
        handAnchors = in.hands;
        sitting = h > 0.53;
        side = !sitting && std::abs(angle) > 1.0 && std::abs(x) > 0.045 * scale && angle * x > 0
            ? (angle > 0 ? 1 : -1)
            : 0;
        body.roll = kneeRoll = ankleRoll = side * halfPi;
        rollVel = 0;
    }
    if (resetEvidence) {
        anchorX = x;
        handAnchors = in.hands;
        resetEvidence = false;
    }
    const double behindPrev = started ? -dot(flat(in.head - hipBase), footward) : 0.;
    const bool lyingBack = !started || behindPrev > 0.25 * scale;
    if (h > 0.44)
        sitting = true;
    if (h < 0.32 && lyingBack)
        sitting = false;
    const double sitGoal = sitting
        ? (lyingBack ? ease((h - 0.31) / 0.48) : std::max(body.sit, ease((h - 0.31) / 0.48)))
        : 0.;
    body.sit = first ? sitGoal : body.sit + (sitGoal - body.sit) * response(dt, 0.23);

    int observed = side;
    if (angle > 0.75)
        observed = 1;
    else if (angle < -0.75)
        observed = -1;
    else if (std::abs(angle) < 0.40)
        observed = 0;
    const int direction = (observed > side) - (observed < side);
    bool handSupports = false;
    for (size_t i = 0; i < in.hands.size(); ++i) {
        if (!in.hands[i]) {
            handAnchors[i].reset();
            continue;
        }
        if (!handAnchors[i])
            handAnchors[i] = in.hands[i];
        if (direction * dot(*in.hands[i] - *handAnchors[i], left) > 0.055 * scale)
            handSupports = true;
    }
    if (candidate != observed) {
        candidate = observed;
        evidence = 0;
    }
    const double minimumShift = (handSupports ? 0.026 : 0.038) * scale;
    if (!sitting && direction && direction * (x - anchorX) > minimumShift) {
        evidence += dt;
        if (evidence >= 0.22) {
            side = observed;
            anchorX = x;
            handAnchors = in.hands;
            evidence = 0;
        }
    } else {
        evidence = 0;
        if (side && observed == side && side * (x - anchorX) > 0)
            anchorX = x;
        else if (!side && observed == 0 && std::abs(angle) < 0.22)
            anchorX += (x - anchorX) * response(dt, 1.4);
    }
    if (sitting) {
        side = candidate = 0;
        anchorX = x;
        handAnchors = in.hands;
    }
    // Smooth continuous roll target: keep supine face turns planted, but once torso shift
    // confirms a roll, follow the actual roll angle continuously with a critically damped S-curve.
    double rollTarget = side * halfPi;
    if (sitting) {
        rollTarget = 0.;
    } else if (rollFollowAngle) {
        // Direct continuous roll linked to head roll angle (0..+-90 deg) with a small rest deadzone.
        const double absA = std::abs(angle);
        const double deadzone = 0.12; // ~7 deg
        const double mapped = std::clamp((absA - deadzone) / (1.35 - deadzone), 0., 1.);
        const double curve = std::lerp(mapped, ease(mapped), 0.35);
        rollTarget = std::copysign(halfPi * curve, angle);
        side = body.roll > 0.65 ? 1 : (body.roll < -0.65 ? -1 : 0);
        candidate = observed = side;
        evidence = 0;
    } else if (side == 0) {
        const int lookDir = (angle > 0.35) - (angle < -0.35);
        const double shift = lookDir * (x - anchorX);
        if (lookDir && shift > minimumShift) {
            const double shiftBlend = ease((shift - minimumShift) / (0.045 * scale));
            const double angleFrac = ease((std::abs(angle) - 0.35) / 0.90);
            rollTarget = lookDir * halfPi * angleFrac * shiftBlend;
        } else {
            rollTarget = 0.;
        }
    } else {
        const double heldFrac = std::clamp(ease((side * angle - 0.25) / 0.95), 0.55, 1.0);
        rollTarget = side * halfPi * heldFrac;
        if (direction && direction * (x - anchorX) > minimumShift) {
            const double returnBlend
                = ease((direction * (x - anchorX) - minimumShift) / (0.045 * scale));
            rollTarget = std::lerp(rollTarget, observed * halfPi, returnBlend);
        }
    }
    if (!first) {
        if (rollFollowAngle) {
            body.roll += (rollTarget - body.roll) * response(dt, 0.14);
            rollVel = 0;
            kneeRoll += (body.roll - kneeRoll) * response(dt, 0.24);
            ankleRoll += (kneeRoll - ankleRoll) * response(dt, 0.28);
        } else {
            const double omega = 3.6;
            const double accel = omega * omega * (rollTarget - body.roll) - 2.0 * omega * rollVel;
            rollVel += accel * dt;
            body.roll += rollVel * dt;
            kneeRoll += (body.roll - kneeRoll) * response(dt, 0.16);
            ankleRoll += (kneeRoll - ankleRoll) * response(dt, 0.18);
        }
    }

    // A planted pelvis allows neck motion and sit-up torso arcs. Move it only beyond reach,
    // and gently pull only lateral skew back onto the initial footward axis during roll transitions.
    const double sit = body.sit;
    // Pelvis center sits lower when flat on the back than when resting sideways on a hip.
    const double sideHipLift = 0.025 * std::abs(std::sin(body.roll)) * (1 - sit);
    const double hipY = floor + (0.105 + sideHipLift + 0.030 * sit) * scale;
    const double sitAlong = (0.67 - 0.59 * sit) * scale;
    if (first)
        hipBase = flat(in.head) + footward * sitAlong;
    const double torso = 0.67 * scale;
    const double headRise = std::clamp(in.head.y - hipY, 0., torso);
    const double arcReach = std::sqrt(std::max(0., torso * torso - headRise * headRise));
    const double arcAlong = std::max(0.08 * scale, arcReach);
    const double behind = -dot(flat(in.head - hipBase), footward);
    double along = std::lerp(sitAlong, arcAlong, ease(behind / (0.15 * scale)));
    if (sitting && behind < 0.) {
        // Leaning forward over the knees pivots around the planted pelvis rather than pushing it forward.
        const double ahead = -behind;
        const double foldAlong = -std::min(ahead, arcReach);
        along = std::lerp(along, foldAlong, ease(ahead / (0.15 * scale)));
    }
    Vec desired = flat(in.head) + footward * along;
    const Vec previousHipBase = hipBase;
    const double rollActivity = std::clamp(
        std::max(std::abs(rollTarget - body.roll), std::abs(rollTarget - ankleRoll)) / 0.55,
        0., 1.);
    if (rollActivity > 0.02) {
        const double lateralErr = dot(desired - hipBase, left);
        const double lateralDist = std::abs(lateralErr);
        const double transitionSlack = side == 0 ? 0. : 0.12 * scale;
        if (lateralDist > transitionSlack) {
            const double tau = side == 0 ? 0.25 : 0.35;
            const double pull = std::copysign(
                (lateralDist - transitionSlack) * rollActivity * response(dt, tau), lateralErr);
            hipBase = hipBase + left * pull;
        }
    }
    if (flexibleSpine) {
        // Minimal-assumption 3D flexible-spine envelope: keep pelvis planted while the head stays
        // within physical 2-link spine reach, lateral bend, and supine extension; yield smoothly beyond.
        const Vec rel = flat(in.head - hipBase);
        const double alongHead = dot(rel, footward);
        const double latHead = dot(rel, left);
        const double dy = std::max(0., in.head.y - hipY);
        const double torsoMax = 0.76 * scale;
        const double maxHoriz
            = std::max(0.16 * scale, std::sqrt(std::max(0., torsoMax * torsoMax - dy * dy)));
        Vec targetHip = hipBase;
        const double relLen = length(rel);
        if (relLen > maxHoriz)
            targetHip = targetHip + unit(rel, { }) * (relLen - maxHoriz);
        const double maxLat = std::lerp(0.16, 0.26, sit) * scale;
        const double targetLat = dot(flat(in.head - targetHip), left);
        if (std::abs(targetLat) > maxLat)
            targetHip = targetHip + left * std::copysign(std::abs(targetLat) - maxLat, targetLat);
        if (!sitting) {
            const double minBehind = 0.51 * scale * (1.0 - sit);
            const double targetAlong = dot(flat(in.head - targetHip), footward);
            if (-targetAlong < minBehind)
                targetHip = targetHip + footward * (targetAlong + minBehind);
        }
        hipBase = limitStep(hipBase, targetHip, 0.45 * scale * dt);
    } else {
        Vec excess = flat(desired - hipBase);
        const double slack = (0.16 + 0.08 * sit) * scale;
        const bool seatedLocked = sitting && !lyingBack
            && length(flat(in.head - hipBase)) <= 0.85 * scale;
        if (!seatedLocked && length(excess) > slack)
            hipBase = hipBase
                + unit(excess, { }) * (std::min(length(excess) - slack, 0.45 * scale * dt));
    }
    hipBase = limitStep(previousHipBase, hipBase, 0.45 * scale * dt);
    Vec hip = hipBase;
    hip.y = hipY;
    const Vec headLook = horizontalForward(in);
    const double headYaw = std::atan2(dot(headLook, left), dot(headLook, footward));
    const double targetSeatedYaw = sit > 0.01 ? std::clamp(headYaw, -2.1, 2.1) * sit : 0.;
    seatedYaw = first ? targetSeatedYaw
                      : seatedYaw + (targetSeatedYaw - seatedYaw) * response(dt, 0.16);
    const double waistYaw = std::clamp(seatedYaw * 0.48, -0.95, 0.95);
    const double chestYaw = std::clamp(seatedYaw * 0.72, -1.30, 1.30);
    const Vec lyingVentral = up * std::cos(body.roll) + left * std::sin(body.roll);
    const Vec waistVentral = unit(
        lyingVentral * (1 - sit) + (footward * std::cos(waistYaw) + left * std::sin(waistYaw)) * sit,
        up
    );
    const Vec chestVentral = unit(
        lyingVentral * (1 - sit) + (footward * std::cos(chestYaw) + left * std::sin(chestYaw)) * sit,
        up
    );
    Vec chest = middle(in.head, hip, 0.26 * scale, 0.44 * scale, chestVentral * (-1));
    chest.y = std::max(chest.y, floor + 0.12 * scale);
    body.nodes[Head] = { in.head, orientation(cross(in.headRight, in.forward), in.forward) };
    body.nodes[Chest] = { chest,
                          orientation(flexibleSpine ? (in.head - chest) : (in.head - hip),
                                      chestVentral) };
    body.nodes[Waist] = { hip, orientation(chest - hip, waistVentral) };

    for (int leg = 0; leg < 2; ++leg) {
        const double sign = leg == 0 ? 1. : -1.;
        const int kneeId = LeftKnee + leg, footId = LeftFoot + leg;
        const double turned = std::sin(kneeRoll) * (1 - sit);
        const double upper = std::max(0., -sign * turned);
        const double flex = (0.12 + 0.85 * bed.curl) * std::abs(turned) + 0.16 * upper;
        const Vec socket = hip + left * (sign * 0.095 * scale * std::cos(kneeRoll))
            - up * (sign * 0.075 * scale * turned);
        // Move the free leg ahead of the supporting leg as the pelvis rolls.
        double aturn = std::sin(ankleRoll) * (1 - sit);
        const double support = std::max(0., sign * turned);
        // Supine/seated ankles sit higher off the mattress than a side-lying lower ankle so heels do not sink.
        const double baseFootY = (0.090 - 0.035 * support) * scale;
        Vec footGoal = hip + footward * ((0.80 - 0.28 * flex) * scale)
            + left
                * ((0.10 * sign * std::cos(ankleRoll) + aturn * (0.065 + 0.13 * upper) * bed.curl)
                   * scale);
        footGoal.y = floor + baseFootY + (0.085 * upper) * scale;
        Vec foot = first ? footGoal : body.nodes[footId].p;
        // Keep the contact point within a friction radius, releasing smoothly for larger rolls.
        Vec delta = flat(footGoal - foot);
        const double radius = (0.006 + 0.09 * support) * scale;
        const double footTau = rollFollowAngle ? 0.24 : 0.14;
        const double footYTau = rollFollowAngle ? 0.20 : 0.12;
        if (length(delta) > radius)
            foot = foot + delta * (response(dt, footTau) * (1 - radius / length(delta)));
        foot.y += (footGoal.y - foot.y) * response(dt, footYTau);
        Vec reach = foot - socket;
        if (length(reach) > 0.827 * scale)
            foot = socket + unit(reach, footward) * (0.827 * scale);
        foot.y = std::max(foot.y, floor + baseFootY);
        const double bendUp = std::lerp(std::max(0.12, std::cos(kneeRoll)), 1.0, sit);
        Vec bend = unit(up * bendUp + left * (turned * (1 - sit)), up);
        Vec knee = middle(socket, foot, 0.42 * scale, 0.41 * scale, bend);
        knee.y = std::max(knee.y, floor + 0.06 * scale);
        if (!first)
            knee = limitStep(body.nodes[kneeId].p, knee, 1.8 * scale * dt);
        body.nodes[kneeId] = { knee, orientation(socket - knee, bend) };
        const double footRoll = ankleRoll * (1 - sit);
        Vec toes = up * std::cos(footRoll) + left * std::sin(footRoll);
        Vec shinAxis = blend(
            unit(footward * (-1) + toes * .10, footward * (-1)),
            unit(knee - foot, footward * (-1)),
            std::abs(turned) * 0.85
        );
        body.nodes[footId] = { foot, orientation(shinAxis, toes) };
    }
    diag.initialized = started;
    diag.floorY = floor;
    diag.seatedHeight = seatedHeight;
    diag.normalizedHeadHeight = h;
    diag.lateralX = x;
    diag.anchorX = anchorX;
    diag.headRollAngle = angle;
    diag.minimumShift = minimumShift;
    diag.evidence = evidence;
    diag.side = side;
    diag.observedSide = observed;
    diag.candidateSide = candidate;
    diag.sitting = sitting;
    diag.handSupports = handSupports;
    diag.roll = body.roll;
    diag.kneeRoll = kneeRoll;
    diag.ankleRoll = ankleRoll;
    diag.sit = body.sit;
    diag.pivot = pivot;
    diag.hipBase = hipBase;
    diag.footward = footward;
    diag.left = left;
    diag.bed = bed;
    return body;
}
Vec horizontalForward(const Input& in) {
    if (std::abs(in.headRight.y) < 0.7) {
        Vec byRight = flat(cross(up, in.headRight));
        if (length(byRight) > 0.2)
            return unit(byRight, { 0, 0, -1 });
    }
    return unit(flat(in.forward), unit(cross(up, in.headRight), { 0, 0, -1 }));
}
Skeleton calibrationPose(const Input& in, double height) {
    Skeleton s { };
    const double scale = height / 1.70;
    const Vec forward = horizontalForward(in), lateral = cross(up, forward);
    const Quat q = orientation(up, forward);
    // VRChat pins the calibration avatar to the HMD, including when the user is sitting.
    // Keep the actual 3D HMD rotation on Head so VRChat OSC /head alignment doesn't swing trackers on head pitch/roll.
    Vec floor = in.head - up * (height * 0.94);
    s.nodes[Head] = { in.head, orientation(cross(in.headRight, in.forward), in.forward) };
    s.nodes[Chest] = { floor + up * (height * 0.75), q };
    s.nodes[Waist] = { floor + up * (height * 0.53), q };
    for (int i = 0; i < 2; ++i) {
        Vec base = floor + lateral * ((i == 0 ? 1 : -1) * 0.105 * scale);
        s.nodes[LeftKnee + i] = { base + up * (0.46 * scale) + forward * (0.03 * scale), q };
        s.nodes[LeftFoot + i] = { base + up * (0.05 * scale), q };
    }
    return s;
}
}

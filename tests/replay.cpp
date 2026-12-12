#include "recovery.hpp"
#include <iostream>
#include <stdexcept>

using namespace poya;
constexpr double tick = 1. / 60;
void check(bool ok, const char* label) {
    if (!ok)
        throw std::runtime_error(label);
}
Input sample(double angle, double x, double y, double z, bool hands) {
    Input in { { x, y, z },
               { -std::cos(angle), std::sin(angle), 0 },
               { std::sin(angle), std::cos(angle), 0 },
               { } };
    if (hands) {
        in.hands[0] = Vec { x + .23, .09, z + .32 };
        in.hands[1] = Vec { x - .20, .10, z + .37 };
    }
    return in;
}
void sequence(bool hands) {
    Bed bed { 1.70, .45, { 0, 0, 0 }, { 0, 0, 1.65 } };
    Solver s(bed);
    auto initial = s.step(sample(0, 0, .15, 0, hands), tick);
    check(initial.nodes[LeftFoot].p.y >= .085 && initial.nodes[RightFoot].p.y >= .085,
          "supine ankle clearance keeps heels above mattress");
    auto move = [&](double a, double x, double h, double z, int count) {
        auto pose = sample(a, x, h, z, hands);
        auto prev = s.step(pose, tick);
        for (int i = 1; i < count; ++i) {
            auto next = s.step(pose, tick);
            for (int j = Waist; j < Count; ++j) {
                auto q = next.nodes[j].q;
                check(
                    finite(next.nodes[j].p)
                        && std::abs(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1) < 1e-6,
                    "valid tracked pose"
                );
                check(length(next.nodes[j].p - prev.nodes[j].p) < .032, "continuous joints");
            }
            prev = next;
        }
        return prev;
    };
    auto face = move(1.15, .014, .16, 0, 150);
    check(std::abs(face.roll) < .01, "face turn on pillow");
    for (int j : { Waist, LeftFoot, RightFoot })
        check(length(face.nodes[j].p - initial.nodes[j].p) < .001, "planted contact");
    for (int i = 0; i < 160; ++i) {
        double angle = 1.25 * std::min(i / 60., 1.);
        auto turn
            = sample(angle, .09 * std::sin(angle), .15 - .09 * (1 - std::cos(angle)), 0, hands);
        auto gaze = s.step(turn, tick);
        check(
            std::abs(gaze.roll) < .01
                && length(gaze.nodes[Waist].p - initial.nodes[Waist].p) < .001,
            "realistic face-turn arc around a stationary neck"
        );
    }
    auto pillow = move(1.1, .015, .31, -.03, 55);
    check(pillow.sit < .01, "pillow adjustment");
    for (int dir : { 1, -1 }) {
        auto side = move(dir * 1.38, dir * .115, .18, 0, 180);
        check(dir * side.roll > 1.45, "sustained lateral roll");
        int upper = dir > 0 ? RightKnee : LeftKnee, lower = dir > 0 ? LeftKnee : RightKnee;
        check(side.nodes[upper].p.y - side.nodes[lower].p.y > .06, "asymmetric knees");
        check(side.nodes[upper].p.y < .25, "upper knee stays near hip height when side-lying");
        check(side.nodes[lower + 2].p.y < .065, "support foot on mattress");
        check(dir * (side.nodes[upper].p.x - side.nodes[lower].p.x) > .025, "upper knee forward");
        auto neutral = move(0, 0, .15, 0, 150);
        check(std::abs(neutral.roll) < .02, "rolling back");
    }
    auto seated = move(0, .005, .80, .51, 150);
    check(seated.sit > .96 && seated.nodes[Waist].p.y < .18, "long sitting");
    check(move(0, .005, .38, .22, 80).sit > .01, "exit hysteresis");
    check(move(0, 0, .21, 0, 140).sit < .005, "lying again");
    s.interrupt();
    check(std::abs(move(1.2, .13, .19, 0, 100).roll) < .05, "lost tracking resets roll evidence");
    auto upright = calibrationPose(sample(0, 0, 1.70 * .94, 0, hands), 1.70);
    check(
        upright.nodes[Waist].p.y > .85 && upright.nodes[LeftFoot].p.y < .06, "standing calibration"
    );
    // Pitched-down HMD during calibration must preserve true 3D Head rotation (for VRChat OSC /head)
    // and keep a stable horizontal forward axis.
    Input pitched { { 0, 1.60, 0 }, { 1, 0, 0 }, { 0, -0.95, -0.31225 }, { } };
    auto calPitched = calibrationPose(pitched, 1.70);
    Vec headFwd = rotate(calPitched.nodes[Head].q, { 0, 0, -1 });
    check(headFwd.y < -0.90, "calibration head preserves real HMD pitch");
    check(calPitched.nodes[LeftFoot].p.x < -0.09 && calPitched.nodes[RightFoot].p.x > 0.09,
          "calibration feet stay aligned when looking down");
}
int main() {
    try {
        sequence(false);
        sequence(true);
        check(!Bed { 1.7, .45, { }, { } }.valid(), "bed axis validation");
        Frame frame { };
        frame.sampleNs = 100;
        frame.valid = 1;
        check(usable(frame, 100) && !usable(frame, 300000101), "stale pose rejection");
        frame.poses[1].q.w = 0;
        check(!usable(frame, 100), "corrupt pose rejection");
        Recovery recovery;
        Frame previous { };
        previous.valid = 1;
        previous.sampleNs = 1;
        recovery.resume(previous);
        for (int i = 0; i < 40; ++i) {
            Frame target { };
            target.valid = 1;
            target.sampleNs = i + 2;
            for (auto& pose : target.poses)
                pose = { { .4, .2, 0 }, { -1, 0, 0, 0 } };
            recovery.apply(target, tick);
            for (size_t j = 0; j < 5; ++j)
                check(
                    length(target.poses[j].p - previous.poses[j].p) < (i == 0 ? .002 : .020),
                    "smooth reacquisition"
                );
            check(usable(target, target.sampleNs), "normalised rotation across reconnect");
            previous = target;
        }
        check(length(previous.poses[0].p - Vec { .4, .2, 0 }) < 1e-7, "recovery reaches new pose");
        Solver overnight({ 1.7, .45, { 0, .42, 0 }, { 1.6, .42, 0 } });
        Input rest { { 0, .60, 0 }, { 0, 0, 1 }, up, { } };
        auto first = overnight.step(rest, tick), last = first;
        for (int i = 0; i < 8 * 60 * 60 * 60; ++i)
            last = overnight.step(rest, tick);
        for (int i : { Waist, LeftFoot, RightFoot })
            check(length(last.nodes[i].p - first.nodes[i].p) < .001, "eight-hour contact drift");
        Solver rolling({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
        auto neutral = rolling.step(sample(0, 0, .18, 0, true), tick);
        double maxReturn = 0;
        constexpr int cycle = 10 * 60 * 60;
        for (int i = 0; i < 8 * 60 * 60 * 60; ++i) {
            int phase = i % cycle, turn = i / cycle;
            if (phase >= 24000 && phase < 24060) {
                if (phase == 24000) rolling.interrupt();
                continue;
            }
            double weight = std::clamp(std::min((phase-120.)/60., (18060.-phase)/60.), 0., 1.);
            double side = (turn % 2 ? -1. : 1.) * weight;
            auto pose = sample(1.4*side, .14*side, .18, 0, turn%3 && phase>600);
            auto& replay = rolling.step(pose, tick);
            if (phase==900) check(side*replay.roll>1.45, "overnight roll recognized");
            if (phase==cycle-1) for (int j : { Waist, LeftFoot, RightFoot })
                maxReturn = std::max(maxReturn, length(replay.nodes[j].p-neutral.nodes[j].p));
        }
        check(maxReturn<.012, "no accumulating drift across 48 rolls and tracking gaps");
        // Wide roll exceeding hip slack should gently recenter along the initial footward axis on return.
        {
            Solver wide({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
            auto base = wide.step(sample(0, 0, .18, 0, true), tick);
            for (int i = 0; i < 240; ++i)
                wide.step(sample(1.4, .28, .18, 0, true), tick);
            Skeleton returned { };
            for (int i = 0; i < 240; ++i)
                returned = wide.step(sample(0, 0, .18, 0, true), tick);
            check(std::abs(returned.nodes[Waist].p.x - base.nodes[Waist].p.x) < .03,
                  "hip recenters toward initial footward axis after wide roll");
            Vec midFoot = (returned.nodes[LeftFoot].p + returned.nodes[RightFoot].p) * 0.5;
            check(std::abs(midFoot.x - base.nodes[Waist].p.x) < .035,
                  "feet recenter toward initial footward axis after wide roll");
            // Supine anchorX should also recenter when shifting gently while face-up.
            for (int i = 0; i < 240; ++i)
                wide.step(sample(0, .08, .18, 0, true), tick);
            check(std::abs(wide.diagnostics().anchorX - wide.diagnostics().lateralX) < .01,
                  "supine roll anchor recenters to avoid left/right bias");
            // Sitting up along a natural torso arc from supine should keep the pelvis planted.
            Solver situp({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
            auto lying = situp.step(sample(0, 0, .15, 0, true), tick);
            const Vec plantedHip = flat(lying.nodes[Waist].p);
            double maxHipSlide = 0;
            for (int i = 0; i <= 90; ++i) {
                double t = i / 90.;
                double pitch = t * 1.45;
                double y = 0.14 + 0.67 * std::sin(pitch);
                double z = 0.67 * (1. - std::cos(pitch));
                auto s = situp.step(sample(0, 0, y, z, true), tick);
                maxHipSlide = std::max(maxHipSlide, length(flat(s.nodes[Waist].p) - plantedHip));
            }
            for (int i = 0; i <= 90; ++i) {
                double t = 1. - i / 90.;
                double pitch = t * 1.45;
                double y = 0.14 + 0.67 * std::sin(pitch);
                double z = 0.67 * (1. - std::cos(pitch));
                auto s = situp.step(sample(0, 0, y, z, true), tick);
                maxHipSlide = std::max(maxHipSlide, length(flat(s.nodes[Waist].p) - plantedHip));
            }
            check(maxHipSlide < .02, "pelvis stays planted during sit-up and lie-down arc");
            // Looking left/right while seated should twist waist and chest smoothly without moving feet.
            for (int i = 0; i < 120; ++i)
                situp.step(sample(0, 0, .80, .59, true), tick);
            auto seatedCenter = situp.step(sample(0, 0, .80, .59, true), tick);
            for (double dir : { 1., -1. }) {
                Input look { { 0, .80, .59 }, { 0, 0, dir }, { dir, 0, 0 }, { } };
                Skeleton twisted { };
                for (int i = 0; i < 90; ++i)
                    twisted = situp.step(look, tick);
                Vec waistFwd = rotate(twisted.nodes[Waist].q, { 0, 0, -1 });
                Vec chestFwd = rotate(twisted.nodes[Chest].q, { 0, 0, -1 });
                check(dir * waistFwd.x > 0.55 && dir * chestFwd.x > dir * waistFwd.x,
                      "seated head turn twists waist and chest smoothly");
                check(length(flat(twisted.nodes[Waist].p - seatedCenter.nodes[Waist].p)) < .002,
                      "seated twist keeps pelvis planted");
            }
            // Partial roll with body shift should ease smoothly to an intermediate angle without snapping.
            Solver smoothRoll({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
            smoothRoll.step(sample(0, 0, .18, 0, true), tick);
            double prevRoll = 0, maxRollStep = 0;
            for (int i = 0; i < 120; ++i) {
                double t = std::min(1., i / 60.);
                auto s = smoothRoll.step(sample(0.75 * t, 0.13 * t, .18, 0, true), tick);
                maxRollStep = std::max(maxRollStep, std::abs(s.roll - prevRoll));
                prevRoll = s.roll;
            }
            check(prevRoll > 0.25 && prevRoll < 1.15 && maxRollStep < 0.04,
                  "partial roll transitions smoothly to intermediate angle");
            // Angle-linked roll mode follows head roll angle continuously without a shift threshold.
            Solver angleMode({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
            angleMode.setRollFollowAngle(true);
            angleMode.step(sample(0, 0, .18, 0, true), tick);
            auto settle = [&](double a) {
                Skeleton out { };
                for (int i = 0; i < 120; ++i)
                    out = angleMode.step(sample(a, 0, .18, 0, true), tick);
                return out.roll;
            };
            double r0 = settle(0.0);
            double r30 = settle(0.52);
            double r45 = settle(0.79);
            double r90 = settle(1.50);
            double rBack = settle(0.0);
            check(std::abs(r0) < .01 && r30 > .35 && r30 < .65 && r45 > .70 && r45 < 1.05
                      && r90 > 1.50 && std::abs(rBack) < .01,
                  "angle-linked roll follows 0->30->45->90->0 smoothly");
            // Knees and feet must trail behind waist instead of snapping sideways ahead of it.
            Solver trail({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
            trail.setRollFollowAngle(true);
            trail.step(sample(0, 0, .18, 0, true), tick);
            for (int i = 0; i < 15; ++i)
                trail.step(sample(0.60, 0, .18, 0, true), tick);
            const auto& td = trail.diagnostics();
            check(td.roll > td.kneeRoll && td.kneeRoll > td.ankleRoll && td.ankleRoll > 0,
                  "waist leads knees and feet during smooth roll");
            // Leaning forward over the knees while seated must keep pelvis and feet planted.
            Solver lean({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
            lean.step(sample(0, 0, .80, 0, true), tick);
            Skeleton uprightSeat { };
            for (int i = 0; i < 60; ++i)
                uprightSeat = lean.step(sample(0, 0, .80, 0, true), tick);
            const Vec seatHip = flat(uprightSeat.nodes[Waist].p);
            const Vec seatFoot = flat(uprightSeat.nodes[LeftFoot].p);
            double maxForwardSlide = 0;
            for (int i = 0; i <= 90; ++i) {
                double t = i / 90.;
                double pitch = t * 1.25;
                double y = 0.135 + 0.665 * std::cos(pitch);
                double z = 0.665 * std::sin(pitch);
                auto s = lean.step(sample(0, 0, y, z, true), tick);
                maxForwardSlide = std::max(maxForwardSlide, length(flat(s.nodes[Waist].p) - seatHip));
                maxForwardSlide = std::max(maxForwardSlide, length(flat(s.nodes[LeftFoot].p) - seatFoot));
                check(s.sit > 0.90, "deep forward knee-hug stays in seated posture");
            }
            check(maxForwardSlide < .002, "seated forward lean keeps pelvis and feet completely planted");
            // Flexible spine follows real seated scooting beyond spine reach, while locked stays frozen.
            {
                Solver flexScoot({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
                Solver lockScoot({ 1.7, .45, { 0, 0, 0 }, { 0, 0, 1.6 } });
                flexScoot.setFlexibleSpine(true);
                lockScoot.setFlexibleSpine(false);
                auto fStart = flexScoot.step(sample(0, 0, .80, 0, true), tick);
                auto lStart = lockScoot.step(sample(0, 0, .80, 0, true), tick);
                for (int i = 0; i < 60; ++i) {
                    fStart = flexScoot.step(sample(0, 0, .80, 0, true), tick);
                    lStart = lockScoot.step(sample(0, 0, .80, 0, true), tick);
                }
                Skeleton fEnd { }, lEnd { };
                for (int i = 0; i < 90; ++i) {
                    double t = std::min(1., i / 60.);
                    Input scoot = sample(0, .42 * t, .80, .52 * t, true);
                    fEnd = flexScoot.step(scoot, tick);
                    lEnd = lockScoot.step(scoot, tick);
                }
                double flexMove = length(flat(fEnd.nodes[Waist].p - fStart.nodes[Waist].p));
                double lockMove = length(flat(lEnd.nodes[Waist].p - lStart.nodes[Waist].p));
                check(flexMove > 0.15 && lockMove < 0.01,
                      "flexible spine follows seated scooting beyond spine reach while locked stays fixed");
            }
        }
        std::cout << "Both hand modes passed. Eight simulated hours at 60 Hz, planted contact "
                     "drift < 1 mm. Peak return error across 48 rolls: " << 1000*maxReturn << " mm.\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

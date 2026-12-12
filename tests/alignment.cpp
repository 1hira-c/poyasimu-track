#include "solver.hpp"
#include <iostream>
#include <stdexcept>

using namespace poya;
namespace {
void check(bool value, const char* label) {
    if (!value)
        throw std::runtime_error(label);
}
// Two measurements of exactly the same physical pose in different room origins.
Vec rotate(Vec v) { return { v.z, v.y, -v.x }; }
Vec relocate(Vec p) { return rotate(p) + Vec { 3, .6, -2 }; }

void seatedWorkflow() {
    BodySize size { 1.70, .74 };
    Input in { { 2, 1.12, 3 }, { 1, 0, 0 }, { 0, 0, -1 }, {} };
    auto neutral = calibrationPose(in, size.height);
    check(neutral.nodes[Head].p.y == in.head.y && neutral.nodes[Waist].p.y < in.head.y
              && neutral.nodes[LeftFoot].p.y < 0, "T-pose follows the seated HMD through the floor");
    SeatedAlignment gesture;
    auto press = [&](float left, float right) {
        return gesture.capture(in, std::array { left, right }, size, .45);
    };
    in.hands = { in.head + Vec { -.60, -.1, 0 }, in.head + Vec { .60, -.1, 0 } };
    press(0, 0);
    check(!press(1, 1), "VRChat T-pose click is separate");
    in.hands = { in.head + Vec { -.15, -.15, -.48 }, in.head + Vec { .15, -.17, -.54 } };
    press(.75, .73);
    check(!press(1, 1), "must release the T-pose click");
    press(0, 0);
    check(!press(1, 0), "one trigger cannot align");
    const auto right = in.hands[1];
    in.hands[1].reset();
    check(!press(1, 1), "both controllers must be tracked");
    in.hands[1] = right;
    check(!press(1, 1), "held triggers after reconnect cannot align");
    press(0, 0);
    in.forward = { .3, 0, -.954 };
    auto bed = press(.95, .92);
    check(bed && length(bed->pillow - Vec { 2, .38, 3 }) < 1e-8
              && length(bed->toe - bed->pillow - Vec { 0, 0, -1 }) < 1e-8,
          "seat below HMD and heading from hands, independent of small head turns");
    check(!press(1, 1), "one press captures once");

    in.head = relocate(in.head);
    in.headRight = rotate(in.headRight);
    in.forward = rotate(in.forward);
    for (auto& hand : in.hands)
        hand = relocate(*hand);
    auto neutralMoved = calibrationPose(in, size.height);
    check(length(neutralMoved.nodes[Head].p - relocate(neutral.nodes[Head].p)) < 1e-8,
          "neutral HMD anchor follows room translation");
    press(0, 0);
    auto movedBed = press(1, 1);
    check(movedBed && length(movedBed->pillow - relocate(bed->pillow)) < 1e-8
              && length(movedBed->toe - relocate(bed->toe)) < 1e-8, "fresh origin and yaw");
    auto body = Solver(*movedBed).step(in, 1. / 60);
    auto hip = body.nodes[Waist].p;
    check(body.sit > .99 && length(flat(hip - in.head)) < .09,
          "initial long-sitting pelvis under the HMD");
    check(dot(flat(body.nodes[LeftFoot].p - hip), movedBed->toe - movedBed->pillow) > .7
              && std::abs(body.nodes[RightFoot].p.y - (movedBed->pillow.y + .09)) < 1e-8,
          "legs extend along the registered mattress");

    // Space drag (translation + yaw rotation) relocates the bed seamlessly without resetting alignment.
    Solver dragged(*bed);
    Input lying { { 2, .56, 3 }, { 1, 0, 0 }, { 0, 1, 0 }, {} };
    auto beforeDrag = dragged.step(lying, 1. / 60);
    Vec dragT { -1.2, .45, 2.3 };
    Quat dragR = orientation(up, { 1, 0, 0 });
    dragged.relocateSpace(dragT, dragR);
    Input afterIn { dragT + rotate(dragR, lying.head), rotate(dragR, lying.headRight),
                    rotate(dragR, lying.forward), {} };
    auto afterDrag = dragged.step(afterIn, 1. / 60);
    check(std::abs(afterDrag.sit - beforeDrag.sit) < 1e-6
              && std::abs(afterDrag.roll - beforeDrag.roll) < 1e-6
              && length(afterDrag.nodes[Waist].p - (dragT + rotate(dragR, beforeDrag.nodes[Waist].p)))
                  < 1e-4,
          "space drag preserves lying posture and bed alignment");

    // Simulate SteamVR / OVR Advanced Settings Space Drag changing Raw->Standing origin (M_old -> M_new).
    struct Rigid {
        Vec t;
        Quat q;
        Vec toStanding(Vec pRaw) const { return t + rotate(q, pRaw); }
        Vec toRaw(Vec pStand) const { return rotate(conjugate(q), pStand - t); }
    };
    Rigid mOld { { 0.4, -0.2, 0.7 }, orientation(up, unit({ 0.3, 0, -0.95 }, { 0, 0, -1 })) };
    Rigid mNew { { -1.1, 0.85, -0.5 }, orientation(up, unit({ -0.8, 0, -0.6 }, { 0, 0, -1 })) };
    Vec rawHead = mOld.toRaw(lying.head);
    Vec rawRight = rotate(conjugate(mOld.q), lying.headRight);
    Vec rawFwd = rotate(conjugate(mOld.q), lying.forward);

    Solver ovr(*bed);
    auto beforeOvr = ovr.step(lying, 1. / 60);
    Vec rawWaistBefore = mOld.toRaw(beforeOvr.nodes[Waist].p);
    Vec rawFootBefore = mOld.toRaw(beforeOvr.nodes[LeftFoot].p);

    Quat shiftR = normalize(multiply(mNew.q, conjugate(mOld.q)));
    Vec shiftT = mNew.t - rotate(shiftR, mOld.t);
    ovr.relocateSpace(shiftT, shiftR);

    Input afterOvrIn { mNew.toStanding(rawHead), rotate(mNew.q, rawRight), rotate(mNew.q, rawFwd), {} };
    auto afterOvr = ovr.step(afterOvrIn, 1. / 60);
    Vec rawWaistAfter = mNew.toRaw(afterOvr.nodes[Waist].p);
    Vec rawFootAfter = mNew.toRaw(afterOvr.nodes[LeftFoot].p);
    check(std::abs(afterOvr.sit - beforeOvr.sit) < 1e-6
              && std::abs(afterOvr.roll - beforeOvr.roll) < 1e-6
              && length(rawWaistAfter - rawWaistBefore) < 1e-5
              && length(rawFootAfter - rawFootBefore) < 1e-5,
          "SteamVR origin shift keeps raw tracker poses invariant under OVR space drag");
}
}
int main() {
    try {
        seatedWorkflow();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}

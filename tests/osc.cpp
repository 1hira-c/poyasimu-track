#include "osc.hpp"
#include <array>
#include <cmath>
#include <cstring>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <thread>

using namespace poya;

namespace {

constexpr double kDegToRad = std::numbers::pi / 180.0;

void check(bool cond, const char* msg) {
    if (!cond)
        throw std::runtime_error(msg);
}

using Mat3 = std::array<std::array<double, 3>, 3>;

Mat3 mul(const Mat3& a, const Mat3& b) {
    Mat3 c { };
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                c[i][j] += a[i][k] * b[k][j];
    return c;
}

Mat3 expectedUnityMatrixFromRhQuat(Quat q) {
    q = normalize(q);
    Vec rx = rotate(q, { 1, 0, 0 });
    Vec ry = rotate(q, { 0, 1, 0 });
    Vec rz = rotate(q, { 0, 0, 1 });
    // M * R_rh * M where M = diag(1, 1, -1)
    return Mat3 { {
        { rx.x, ry.x, -rz.x },
        { rx.y, ry.y, -rz.y },
        { -rx.z, -ry.z, rz.z },
    } };
}

Mat3 unityMatrixFromEulerZxy(UnityEulerDeg e) {
    const double ax = e.x * kDegToRad;
    const double ay = e.y * kDegToRad;
    const double az = e.z * kDegToRad;
    const double cx = std::cos(ax), sx = std::sin(ax);
    const double cy = std::cos(ay), sy = std::sin(ay);
    const double cz = std::cos(az), sz = std::sin(az);

    Mat3 rx { { { 1, 0, 0 }, { 0, cx, -sx }, { 0, sx, cx } } };
    Mat3 ry { { { cy, 0, sy }, { 0, 1, 0 }, { -sy, 0, cy } } };
    Mat3 rz { { { cz, -sz, 0 }, { sz, cz, 0 }, { 0, 0, 1 } } };
    return mul(ry, mul(rx, rz));
}

Quat axisAngle(Vec axis, double deg) {
    axis = unit(axis, { 0, 1, 0 });
    double half = 0.5 * deg * kDegToRad;
    double s = std::sin(half);
    return normalize({ std::cos(half), axis.x * s, axis.y * s, axis.z * s });
}

void verifyQuatConversion(Quat q, const char* label) {
    UnityEulerDeg euler = rightHandedToUnityEulerDeg(q);
    Mat3 expected = expectedUnityMatrixFromRhQuat(q);
    Mat3 actual = unityMatrixFromEulerZxy(euler);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (std::abs(expected[i][j] - actual[i][j]) > 1e-5)
                throw std::runtime_error(std::string("Matrix mismatch for ") + label);
        }
    }
}

void testCoordinateAndEulerMath() {
    Vec p = rightHandedToUnityPos({ 1.2, 0.8, -2.5 });
    check(std::abs(p.x - 1.2) < 1e-9 && std::abs(p.y - 0.8) < 1e-9 && std::abs(p.z - 2.5) < 1e-9,
          "rightHandedToUnityPos flips Z");

    verifyQuatConversion({ 1, 0, 0, 0 }, "identity");
    // Turn right 90 deg in RH = -90 deg around +Y -> Unity Yaw = +90 deg
    Quat turnRight = axisAngle({ 0, 1, 0 }, -90.0);
    auto trEuler = rightHandedToUnityEulerDeg(turnRight);
    check(std::abs(trEuler.y - 90.0) < 1e-5 && std::abs(trEuler.x) < 1e-5
              && std::abs(trEuler.z) < 1e-5,
          "turn right 90deg -> Unity +90 Y");
    verifyQuatConversion(turnRight, "turnRight");

    // Look straight up (+90 deg around +X in RH) -> Unity Pitch = -90 deg (gimbal lock)
    Quat lookUp = axisAngle({ 1, 0, 0 }, 90.0);
    auto luEuler = rightHandedToUnityEulerDeg(lookUp);
    check(std::abs(luEuler.x - (-90.0)) < 1e-5, "look up -> Unity -90 X");
    verifyQuatConversion(lookUp, "lookUp gimbal lock");

    // Look straight down (-90 deg around +X in RH) -> Unity Pitch = +90 deg (gimbal lock)
    verifyQuatConversion(axisAngle({ 1, 0, 0 }, -90.0), "lookDown gimbal lock");

    // Gimbal lock combined with arbitrary yaw (lying supine at various bed headings!)
    for (double yaw : { -150.0, -90.0, -35.0, 0.0, 42.0, 90.0, 175.0 }) {
        verifyQuatConversion(multiply(axisAngle({ 0, 1, 0 }, yaw), lookUp), "supine at yaw");
        verifyQuatConversion(multiply(axisAngle({ 0, 1, 0 }, yaw), axisAngle({ 1, 0, 0 }, -90.0)),
                             "prone at yaw");
    }

    // General oblique rotations
    for (double ax : { -75.0, -20.0, 0.0, 33.0, 82.0 }) {
        for (double ay : { -130.0, -45.0, 15.0, 110.0 }) {
            for (double az : { -85.0, 0.0, 60.0 }) {
                Quat q = multiply(axisAngle({ 0, 1, 0 }, ay),
                                  multiply(axisAngle({ 1, 0, 0 }, ax), axisAngle({ 0, 0, 1 }, az)));
                verifyQuatConversion(q, "oblique rotation");
            }
        }
    }
}

std::vector<uint8_t> encodeSingleFloatOsc(const std::string& addr, float val) {
    std::vector<uint8_t> out;
    out.insert(out.end(), addr.begin(), addr.end());
    out.insert(out.end(), 4 - (addr.size() % 4), 0);
    const char tag[] = ",f\0";
    out.insert(out.end(), tag, tag + 4);
    uint32_t bits = 0;
    std::memcpy(&bits, &val, 4);
    out.push_back(static_cast<uint8_t>((bits >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((bits >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((bits >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(bits & 0xFF));
    return out;
}

void testOscUdpRoundTrip() {
    ensureSocketsInitialized();
    // 1. Test VrchatOscSender -> local UDP receiver socket
#ifdef _WIN32
    SocketHandle rxFd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    check(validSocket(rxFd) && setNonBlocking(rxFd), "create udp rx socket");
#else
    SocketHandle rxFd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    check(validSocket(rxFd), "create udp rx socket");
#endif
    sockaddr_in addr { };
    addr.sin_family = AF_INET;
    addr.sin_port = htons(0);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    check(::bind(rxFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0, "bind udp rx");
    socklen_t len = sizeof(addr);
    check(getsockname(rxFd, reinterpret_cast<sockaddr*>(&addr), &len) == 0, "getsockname");
    const uint16_t rxPort = ntohs(addr.sin_port);

    VrchatOscSender sender;
    check(sender.configure("127.0.0.1", rxPort), "configure OSC sender");

    Input in { { 0.1, 1.6, -0.2 }, { 1, 0, 0 }, { 0, 0, -1 }, {} };
    Skeleton body = calibrationPose(in, 1.70);
    check(sender.sendTrackers(body, true), "sendTrackers succeeds");

    int receivedCount = 0;
    bool sawHeadPos = false, sawWaistPos = false, sawFoot5Rot = false;
    uint8_t buf[1024];
    for (int i = 0; i < 32; ++i) {
        PollFd pfd { rxFd, POLLIN, 0 };
        if (socketPoll(&pfd, 1, 50) <= 0)
            break;
        ptrdiff_t n = socketRecv(rxFd, buf, sizeof(buf), true);
        if (n <= 0)
            break;
        auto msgs = decodeOscPacket(buf, static_cast<size_t>(n));
        for (const auto& m : msgs) {
            ++receivedCount;
            if (m.address == "/tracking/trackers/head/position")
                sawHeadPos = true;
            if (m.address == "/tracking/trackers/1/position")
                sawWaistPos = true;
            if (m.address == "/tracking/trackers/5/rotation")
                sawFoot5Rot = true;
        }
    }
    closeSocket(rxFd);
    check(receivedCount == 12 && sawHeadPos && sawWaistPos && sawFoot5Rot,
          "all 12 OSC tracker messages (head + 5 trackers pos/rot) received");

    // 2. Test VrchatOscReceiver receiving GestureLeftWeight / GestureRightWeight
    // Bind on an ephemeral port using OS-assigned port by probing socket first
#ifdef _WIN32
    SocketHandle probeFd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#else
    SocketHandle probeFd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
#endif
    sockaddr_in probeAddr { };
    probeAddr.sin_family = AF_INET;
    probeAddr.sin_port = htons(0);
    inet_pton(AF_INET, "127.0.0.1", &probeAddr.sin_addr);
    check(::bind(probeFd, reinterpret_cast<sockaddr*>(&probeAddr), sizeof(probeAddr)) == 0,
          "probe bind");
    socklen_t plen = sizeof(probeAddr);
    getsockname(probeFd, reinterpret_cast<sockaddr*>(&probeAddr), &plen);
    const uint16_t testRecvPort = ntohs(probeAddr.sin_port);
    closeSocket(probeFd);

    VrchatOscReceiver receiver;
    check(receiver.configure(testRecvPort), "configure OSC receiver");

#ifdef _WIN32
    SocketHandle txFd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#else
    SocketHandle txFd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
#endif
    sockaddr_in dst { };
    dst.sin_family = AF_INET;
    dst.sin_port = htons(testRecvPort);
    inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);

    auto pL = encodeSingleFloatOsc("/avatar/parameters/GestureLeftWeight", 0.35f);
    auto pR = encodeSingleFloatOsc("/avatar/parameters/GestureRightWeight", 0.85f);
    check(::sendto(txFd, reinterpret_cast<const char*>(pL.data()), static_cast<int>(pL.size()), 0,
                   reinterpret_cast<sockaddr*>(&dst), sizeof(dst))
              == static_cast<int>(pL.size()),
          "send GestureLeftWeight");
    check(::sendto(txFd, reinterpret_cast<const char*>(pR.data()), static_cast<int>(pR.size()), 0,
                   reinterpret_cast<sockaddr*>(&dst), sizeof(dst))
              == static_cast<int>(pR.size()),
          "send GestureRightWeight");
    closeSocket(txFd);

    OscGestureFallback fb { };
    for (int i = 0; i < 20; ++i) {
        fb = receiver.poll(std::chrono::steady_clock::now());
        if (fb.active && std::abs(fb.leftWeight - 0.35f) < 1e-4
            && std::abs(fb.rightWeight - 0.85f) < 1e-4)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(fb.active && fb.vrchatOscSeen && std::abs(fb.leftWeight - 0.35f) < 1e-4
              && std::abs(fb.rightWeight - 0.85f) < 1e-4,
          "VrchatOscReceiver decoded GestureLeft/RightWeight");
}

}

int main() {
    try {
        testCoordinateAndEulerMath();
        testOscUdpRoundTrip();
        std::cout << "OSC coordinate/Euler (ZXY + gimbal lock) and UDP send/recv tests passed.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}

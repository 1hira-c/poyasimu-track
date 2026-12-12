#pragma once

#include "platform.hpp"
#include "solver.hpp"
#include "trigger_cal.hpp"
#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace poya {

struct UnityEulerDeg {
    double x { 0.0 };
    double y { 0.0 };
    double z { 0.0 };
};

Vec rightHandedToUnityPos(Vec p);
UnityEulerDeg rightHandedToUnityEulerDeg(Quat q);

std::vector<uint8_t> encodeOscVec3(std::string_view address, float x, float y, float z);

struct OscMessage {
    std::string address;
    std::optional<float> floatArg;
    std::optional<int32_t> intArg;
    std::optional<bool> boolArg;
};

std::vector<OscMessage> decodeOscPacket(const uint8_t* data, size_t size);

class VrchatOscSender {
public:
    VrchatOscSender() = default;
    ~VrchatOscSender();
    VrchatOscSender(const VrchatOscSender&) = delete;
    VrchatOscSender& operator=(const VrchatOscSender&) = delete;

    bool configure(const std::string& host, uint16_t port);
    bool sendTrackers(const Skeleton& body, bool sendHead);
    std::string targetLabel() const;

private:
    SocketHandle fd_ { kInvalidSocket };
    std::string host_;
    uint16_t port_ { 0 };
    bool configured_ { false };

    bool sendMessage(std::string_view address, Vec v);
    bool sendMessage(std::string_view address, UnityEulerDeg e);
};

struct OscGestureFallback {
    bool active { false };
    bool vrchatOscSeen { false };
    float leftWeight { 0.0f };
    float rightWeight { 0.0f };
    bool vrMode { false };
    int trackingType { 0 };
};

class VrchatOscReceiver {
public:
    VrchatOscReceiver() = default;
    ~VrchatOscReceiver();
    VrchatOscReceiver(const VrchatOscReceiver&) = delete;
    VrchatOscReceiver& operator=(const VrchatOscReceiver&) = delete;

    bool configure(uint16_t port);
    uint16_t boundPort() const { return boundPort_; }
    bool active() const { return validSocket(fd_); }
    OscGestureFallback poll(std::chrono::steady_clock::time_point now);
    void closeSocket();

private:
    SocketHandle fd_ { kInvalidSocket };
    uint16_t requestedPort_ { 0 };
    uint16_t boundPort_ { 0 };
    bool triedPort_ { false };
    float leftWeight_ { 0.0f };
    float rightWeight_ { 0.0f };
    bool vrMode_ { false };
    int trackingType_ { 0 };
    std::chrono::steady_clock::time_point lastPacketAt_ { };
    std::chrono::steady_clock::time_point lastGestureAt_ { };
};

}

#include "osc.hpp"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <numbers>

namespace poya {

namespace {

using namespace std::chrono_literals;
constexpr double kRadToDeg = 180.0 / std::numbers::pi;

void appendPaddedString(std::vector<uint8_t>& out, std::string_view s) {
    out.insert(out.end(), s.begin(), s.end());
    const size_t pad = 4 - (s.size() % 4);
    out.insert(out.end(), pad, 0);
}

void appendBeFloat(std::vector<uint8_t>& out, float value) {
    if (!std::isfinite(value))
        value = 0.0f;
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    out.push_back(static_cast<uint8_t>((bits >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((bits >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((bits >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(bits & 0xFF));
}

uint32_t readBeU32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16)
        | (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

bool readPaddedString(const uint8_t* data, size_t size, size_t& offset, std::string& out) {
    if (offset >= size)
        return false;
    size_t nul = offset;
    while (nul < size && data[nul] != 0)
        ++nul;
    if (nul >= size)
        return false;
    out.assign(reinterpret_cast<const char*>(data + offset), nul - offset);
    offset = (nul + 4) & ~size_t(3);
    return offset <= size;
}

void decodeOscElement(const uint8_t* data, size_t size, int depth, std::vector<OscMessage>& out) {
    if (depth > 4 || size < 4)
        return;

    if (size >= 16 && std::memcmp(data, "#bundle\0", 8) == 0) {
        size_t pos = 16; // skip "#bundle\0" + 8-byte timetag
        while (pos + 4 <= size) {
            uint32_t elemSize = readBeU32(data + pos);
            pos += 4;
            if (elemSize == 0 || pos + elemSize > size)
                break;
            decodeOscElement(data + pos, elemSize, depth + 1, out);
            pos += elemSize;
        }
        return;
    }

    size_t pos = 0;
    std::string addr;
    if (!readPaddedString(data, size, pos, addr) || addr.empty() || addr[0] != '/')
        return;

    std::string tags;
    if (!readPaddedString(data, size, pos, tags) || tags.empty() || tags[0] != ',')
        return;

    OscMessage msg;
    msg.address = std::move(addr);
    for (size_t i = 1; i < tags.size(); ++i) {
        char t = tags[i];
        if (t == 'f') {
            if (pos + 4 > size)
                return;
            uint32_t bits = readBeU32(data + pos);
            pos += 4;
            float f = 0.0f;
            std::memcpy(&f, &bits, sizeof(f));
            if (std::isfinite(f) && !msg.floatArg)
                msg.floatArg = f;
        } else if (t == 'i') {
            if (pos + 4 > size)
                return;
            int32_t v = static_cast<int32_t>(readBeU32(data + pos));
            pos += 4;
            if (!msg.intArg)
                msg.intArg = v;
        } else if (t == 'T') {
            if (!msg.boolArg)
                msg.boolArg = true;
        } else if (t == 'F') {
            if (!msg.boolArg)
                msg.boolArg = false;
        } else if (t == 's') {
            std::string dummy;
            if (!readPaddedString(data, size, pos, dummy))
                return;
        } else if (t == 'b') {
            if (pos + 4 > size)
                return;
            uint32_t blen = readBeU32(data + pos);
            pos += 4;
            size_t padded = (static_cast<size_t>(blen) + 3) & ~size_t(3);
            if (pos + padded > size)
                return;
            pos += padded;
        } else if (t == 'd' || t == 'h' || t == 't') {
            if (pos + 8 > size)
                return;
            pos += 8;
        } else if (t == 'N' || t == 'I') {
            continue;
        } else {
            break;
        }
    }
    out.push_back(std::move(msg));
}

}

Vec rightHandedToUnityPos(Vec p) { return { p.x, p.y, -p.z }; }

UnityEulerDeg rightHandedToUnityEulerDeg(Quat q) {
    q = normalize(q);
    // Right-handed rotation matrix from q
    const double xx = q.x * q.x;
    const double yy = q.y * q.y;
    const double zz = q.z * q.z;
    const double xy = q.x * q.y;
    const double xz = q.x * q.z;
    const double yz = q.y * q.z;
    const double wx = q.w * q.x;
    const double wy = q.w * q.y;
    const double wz = q.w * q.z;

    const double r00 = 1.0 - 2.0 * (yy + zz);
    const double r02 = 2.0 * (xz + wy);
    const double r10 = 2.0 * (xy + wz);
    const double r11 = 1.0 - 2.0 * (xx + zz);
    const double r12 = 2.0 * (yz - wx);
    const double r20 = 2.0 * (xz - wy);
    const double r22 = 1.0 - 2.0 * (xx + yy);

    // Similarity transform M * R_rh * M with M = diag(1, 1, -1) into Unity left-handed space:
    // U = [[ r00,  r01, -r02],
    //      [ r10,  r11, -r12],
    //      [-r20, -r21,  r22]]
    const double u00 = r00;
    const double u02 = -r02;
    const double u10 = r10;
    const double u11 = r11;
    const double u12 = -r12;
    const double u20 = -r20;
    const double u22 = r22;

    // Decompose U = Ry(y) * Rx(x) * Rz(z) (Unity Euler Z->X->Y order)
    const double sinX = std::clamp(-u12, -1.0, 1.0);
    const double xRad = std::asin(sinX);
    double yRad = 0.0;
    double zRad = 0.0;

    if (std::cos(xRad) > 1e-6) {
        yRad = std::atan2(u02, u22);
        zRad = std::atan2(u10, u11);
    } else {
        // Gimbal lock (e.g. looking straight up/down): absorb yaw into Y with Z = 0
        yRad = std::atan2(-u20, u00);
        zRad = 0.0;
    }

    return { xRad * kRadToDeg, yRad * kRadToDeg, zRad * kRadToDeg };
}

std::vector<uint8_t> encodeOscVec3(std::string_view address, float x, float y, float z) {
    std::vector<uint8_t> buf;
    buf.reserve(address.size() + 24);
    appendPaddedString(buf, address);
    appendPaddedString(buf, ",fff");
    appendBeFloat(buf, x);
    appendBeFloat(buf, y);
    appendBeFloat(buf, z);
    return buf;
}

std::vector<OscMessage> decodeOscPacket(const uint8_t* data, size_t size) {
    std::vector<OscMessage> messages;
    decodeOscElement(data, size, 0, messages);
    return messages;
}

VrchatOscSender::~VrchatOscSender() {
    poya::closeSocket(fd_);
}

bool VrchatOscSender::configure(const std::string& host, uint16_t port) {
    ensureSocketsInitialized();
    const std::string targetHost = host.empty() ? std::string("127.0.0.1") : host;
    if (configured_ && targetHost == host_ && port == port_ && validSocket(fd_))
        return true;

    poya::closeSocket(fd_);
    configured_ = false;
    host_ = targetHost;
    port_ = port;
    if (port == 0)
        return false;

    addrinfo hints { };
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    const std::string portStr = std::to_string(port);
    if (getaddrinfo(targetHost.c_str(), portStr.c_str(), &hints, &res) != 0 || !res)
        return false;

    for (addrinfo* rp = res; rp; rp = rp->ai_next) {
#ifdef _WIN32
        SocketHandle fd = ::socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
        if (!validSocket(fd))
            continue;
        if (!setNonBlocking(fd)) {
            poya::closeSocket(fd);
            continue;
        }
#else
        SocketHandle fd = ::socket(rp->ai_family, rp->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC,
                                   rp->ai_protocol);
        if (!validSocket(fd))
            continue;
#endif
        if (::connect(fd, rp->ai_addr, static_cast<int>(rp->ai_addrlen)) == 0) {
            fd_ = fd;
            configured_ = true;
            break;
        }
        poya::closeSocket(fd);
    }
    freeaddrinfo(res);
    return configured_;
}

bool VrchatOscSender::sendMessage(std::string_view address, Vec v) {
    if (!validSocket(fd_))
        return false;
    auto pkt = encodeOscVec3(address, static_cast<float>(v.x), static_cast<float>(v.y),
                             static_cast<float>(v.z));
    ptrdiff_t n = socketSend(fd_, pkt.data(), pkt.size(), true);
    return n == static_cast<ptrdiff_t>(pkt.size());
}

bool VrchatOscSender::sendMessage(std::string_view address, UnityEulerDeg e) {
    return sendMessage(address, Vec { e.x, e.y, e.z });
}

bool VrchatOscSender::sendTrackers(const Skeleton& body, bool sendHead) {
    if (!configured_ || !validSocket(fd_))
        return false;

    static constexpr std::array<const char*, 5> kPosAddr {
        "/tracking/trackers/1/position",
        "/tracking/trackers/2/position",
        "/tracking/trackers/3/position",
        "/tracking/trackers/4/position",
        "/tracking/trackers/5/position",
    };
    static constexpr std::array<const char*, 5> kRotAddr {
        "/tracking/trackers/1/rotation",
        "/tracking/trackers/2/rotation",
        "/tracking/trackers/3/rotation",
        "/tracking/trackers/4/rotation",
        "/tracking/trackers/5/rotation",
    };

    bool ok = true;
    if (sendHead) {
        const Pose& head = body.nodes[Head];
        if (finite(head.p) && finite(head.q)) {
            ok &= sendMessage("/tracking/trackers/head/position", rightHandedToUnityPos(head.p));
            ok &= sendMessage("/tracking/trackers/head/rotation", rightHandedToUnityEulerDeg(head.q));
        }
    }
    for (size_t i = 0; i < 5; ++i) {
        const Pose& p = body.nodes[Waist + i];
        if (!finite(p.p) || !finite(p.q))
            return false;
        ok &= sendMessage(kPosAddr[i], rightHandedToUnityPos(p.p));
        ok &= sendMessage(kRotAddr[i], rightHandedToUnityEulerDeg(p.q));
    }
    return ok;
}

std::string VrchatOscSender::targetLabel() const {
    if (!configured_)
        return "disabled";
    return host_ + ":" + std::to_string(port_);
}

VrchatOscReceiver::~VrchatOscReceiver() { closeSocket(); }

void VrchatOscReceiver::closeSocket() {
    poya::closeSocket(fd_);
    boundPort_ = 0;
}

bool VrchatOscReceiver::configure(uint16_t port) {
    ensureSocketsInitialized();
    if (triedPort_ && port == requestedPort_)
        return validSocket(fd_);

    closeSocket();
    requestedPort_ = port;
    triedPort_ = true;
    if (port == 0)
        return false;

#ifdef _WIN32
    SocketHandle fd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (!validSocket(fd))
        return false;
    if (!setNonBlocking(fd)) {
        poya::closeSocket(fd);
        return false;
    }
#else
    SocketHandle fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (!validSocket(fd))
        return false;
#endif

    setReuseAddr(fd);

    sockaddr_in addr { };
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        poya::closeSocket(fd);
        return false;
    }

    sockaddr_in actual { };
    socklen_t len = sizeof(actual);
    if (getsockname(fd, reinterpret_cast<sockaddr*>(&actual), &len) == 0)
        boundPort_ = ntohs(actual.sin_port);
    fd_ = fd;
    return true;
}

OscGestureFallback VrchatOscReceiver::poll(std::chrono::steady_clock::time_point now) {
    if (validSocket(fd_)) {
        uint8_t buf[4096];
        for (int i = 0; i < 64; ++i) {
            ptrdiff_t n = socketRecv(fd_, buf, sizeof(buf), true);
            if (n <= 0)
                break;
            auto msgs = decodeOscPacket(buf, static_cast<size_t>(n));
            if (!msgs.empty())
                lastPacketAt_ = now;
            for (const auto& m : msgs) {
                if (m.address == "/avatar/parameters/GestureLeftWeight" && m.floatArg) {
                    leftWeight_ = std::clamp(*m.floatArg, 0.0f, 1.0f);
                    lastGestureAt_ = now;
                } else if (m.address == "/avatar/parameters/GestureRightWeight" && m.floatArg) {
                    rightWeight_ = std::clamp(*m.floatArg, 0.0f, 1.0f);
                    lastGestureAt_ = now;
                } else if (m.address == "/avatar/parameters/VRMode") {
                    if (m.intArg)
                        vrMode_ = (*m.intArg != 0);
                    else if (m.boolArg)
                        vrMode_ = *m.boolArg;
                    else if (m.floatArg)
                        vrMode_ = (*m.floatArg > 0.5f);
                } else if (m.address == "/avatar/parameters/TrackingType") {
                    if (m.intArg)
                        trackingType_ = *m.intArg;
                    else if (m.floatArg)
                        trackingType_ = static_cast<int>(std::round(*m.floatArg));
                }
            }
        }
    }

    OscGestureFallback out { };
    out.vrchatOscSeen = lastPacketAt_ != std::chrono::steady_clock::time_point {}
        && (now - lastPacketAt_) < 10s;
    out.active = lastGestureAt_ != std::chrono::steady_clock::time_point {}
        && (now - lastGestureAt_) < 10s;
    out.leftWeight = leftWeight_;
    out.rightWeight = rightWeight_;
    out.vrMode = vrMode_;
    out.trackingType = trackingType_;
    return out;
}

}

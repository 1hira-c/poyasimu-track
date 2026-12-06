#include "overlay.hpp"
#include <cerrno>
#include <iomanip>
#include <locale>
#include <sstream>

namespace poya {
namespace {
    using namespace std::chrono_literals;
    constexpr auto retryDelay = 500ms;
    constexpr auto ackTimeout = 250ms;
    constexpr char clearMessage[] = "{\"version\":1,\"type\":\"clear\"}\n";

    int connectViewer(const Endpoint& endpoint) {
        int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd < 0)
            return -1;
        ucred owner { };
        socklen_t size = sizeof(owner);
        if (connect(fd, reinterpret_cast<const sockaddr*>(&endpoint.addr), endpoint.length) == 0
            && getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &owner, &size) == 0
            && size == sizeof(owner) && owner.uid == geteuid())
            return fd;
        close(fd);
        return -1;
    }

    struct Bone {
        Node from, to;
        const char* color;
    };
    constexpr Bone bones[] {
        { Head, Chest, "green" }, { Chest, Waist, "green" },
        { Waist, LeftKnee, "cyan" }, { LeftKnee, LeftFoot, "cyan" },
        { Waist, RightKnee, "orange" }, { RightKnee, RightFoot, "orange" }
    };

    void point(std::ostream& out, Vec p) {
        out << '[' << p.x << ',' << p.y << ',' << p.z << ']';
    }
    std::string frameMessage(const Skeleton& body, Vec forward, uint64_t reference) {
        for (const Pose& node : body.nodes)
            if (!finite(node.p))
                return clearMessage;
        std::ostringstream out;
        out.imbue(std::locale::classic());
        out << std::setprecision(12) << "{\"version\":1,\"type\":\"frame\",\"reference\":" << reference
            << ",\"anchor_m\":";
        point(out, body.nodes[Head].p);
        out << ",\"forward_xz\":[" << forward.x << ',' << forward.z << "],\"segments\":[";
        bool first = true;
        for (const Bone& bone : bones) {
            Vec from = body.nodes[bone.from].p, to = body.nodes[bone.to].p;
            if (length(to - from) < 1e-5)
                continue;
            if (!first)
                out << ',';
            first = false;
            out << "{\"from_m\":";
            point(out, from);
            out << ",\"to_m\":";
            point(out, to);
            out << ",\"color\":\"" << bone.color << "\"}";
        }
        if (first)
            return clearMessage;
        out << "]}\n";
        return out.str();
    }
}

SkeletonOverlay::SkeletonOverlay()
    : endpoint("xr-skeleton-overlay-v1." + std::to_string(geteuid())) { }

SkeletonOverlay::~SkeletonOverlay() { disconnect(); }

void SkeletonOverlay::disconnect() {
    if (peer >= 0)
        close(peer);
    peer = -1;
    state = State::Frame;
}

void SkeletonOverlay::update(const Skeleton* body, Vec forward, uint64_t reference,
                             std::chrono::steady_clock::time_point now) {
    if (peer >= 0) {
        // Remember even a single lost sample while the previous frame awaits its ACK.
        if (!body && state == State::Frame)
            state = State::ClearPending;
        unsigned char ack;
        ssize_t n = recv(peer, &ack, 1, 0);
        if (now < ackBy && n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
            return;
        if (now >= ackBy || n != 1 || ack != 0x06) {
            disconnect();
            retryAt = now + retryDelay;
            return;
        }
        if (state == State::ClearSent)
            disconnect();
    }
    if (peer < 0) {
        if (!body || now < retryAt)
            return;
        peer = connectViewer(endpoint);
        if (peer < 0) {
            retryAt = now + retryDelay;
            return;
        }
    }
    auto line = body && state != State::ClearPending ? frameMessage(*body, forward, reference)
                                                     : std::string(clearMessage);
    // Abandon a partial line with its connection so a slow viewer cannot hold up the tracker.
    if (send(peer, line.data(), line.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(line.size())) {
        disconnect();
        retryAt = now + retryDelay;
        return;
    }
    state = line == clearMessage ? State::ClearSent : State::Frame;
    ackBy = now + ackTimeout;
}
}

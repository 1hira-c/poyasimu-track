#pragma once

#include "platform.hpp"
#include "solver.hpp"
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>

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

#ifdef _WIN32
inline uint16_t endpointPortForName(std::string_view name) {
    if (name == "poyasimu-track-v1")
        return 28761;
    if (name == "poyasimu-track-telemetry-v1")
        return 28762;
    if (name == "poyasimu-track-control-v1")
        return 28763;
    if (name == "xr-skeleton-overlay-v1")
        return 28764;
    uint32_t hash = 2166136261u;
    for (unsigned char c : name) {
        hash ^= c;
        hash *= 16777619u;
    }
    return static_cast<uint16_t>(38000u + (hash % 20000u));
}

inline std::string endpointEventName(std::string_view name) {
    std::string out = "Local\\poyasimu-ipc-";
    out.reserve(out.size() + name.size());
    for (char c : name)
        out.push_back(c == '\\' ? '_' : c);
    return out;
}
#endif

struct Endpoint {
    std::string name;
#ifdef _WIN32
    sockaddr_in addr { };
    int length { sizeof(sockaddr_in) };
    uint16_t port { 0 };
    std::string eventName;
    Endpoint() : Endpoint("poyasimu-track-v1") { }
    explicit Endpoint(std::string_view endpointName)
        : name(endpointName), port(endpointPortForName(endpointName)),
          eventName(endpointEventName(endpointName)) {
        if (endpointName.empty())
            throw std::invalid_argument("Endpoint name must not be empty");
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        length = sizeof(addr);
    }
#else
    sockaddr_un addr { };
    socklen_t length { };
    Endpoint() : Endpoint("poyasimu-track-v1." + std::to_string(getuid())) { }
    explicit Endpoint(std::string_view endpointName) : name(endpointName) {
        addr.sun_family = AF_UNIX;
        if (endpointName.size() > sizeof(addr.sun_path) - 1)
            throw std::length_error("Abstract socket name too long");
        std::memcpy(addr.sun_path + 1, endpointName.data(), endpointName.size());
        length = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + endpointName.size());
    }
#endif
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

#ifndef _WIN32
inline bool verifyUnixPeerUid(SocketHandle fd) {
    ucred cred { };
    socklen_t len = sizeof(cred);
    return getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &len) == 0 && len == sizeof(cred)
        && cred.uid == geteuid();
}
#endif

class LocalStreamListener {
public:
    LocalStreamListener() = default;
    ~LocalStreamListener() { close(); }
    LocalStreamListener(const LocalStreamListener&) = delete;
    LocalStreamListener& operator=(const LocalStreamListener&) = delete;

    bool bind(const Endpoint& ep, int backlog = 8) {
        close();
        ensureSocketsInitialized();
#ifdef _WIN32
        HANDLE ev = CreateEventA(nullptr, TRUE, TRUE, ep.eventName.c_str());
        if (!ev || GetLastError() == ERROR_ALREADY_EXISTS) {
            if (ev)
                CloseHandle(ev);
            return false;
        }
        SocketHandle s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (!validSocket(s)) {
            CloseHandle(ev);
            return false;
        }
        setReuseAddr(s);
        if (!setNonBlocking(s)
            || ::bind(s, reinterpret_cast<const sockaddr*>(&ep.addr), ep.length) != 0
            || ::listen(s, backlog) != 0) {
            closeSocket(s);
            CloseHandle(ev);
            return false;
        }
        fd_ = s;
        event_ = ev;
        return true;
#else
        SocketHandle s = ::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (!validSocket(s))
            return false;
        if (::bind(s, reinterpret_cast<const sockaddr*>(&ep.addr), ep.length) != 0
            || ::listen(s, backlog) != 0) {
            closeSocket(s);
            return false;
        }
        fd_ = s;
        return true;
#endif
    }

    SocketHandle accept() const {
        if (!validSocket(fd_))
            return kInvalidSocket;
        while (true) {
            SocketHandle cfd = socketAcceptNonBlocking(fd_);
            if (!validSocket(cfd)) {
                if (isSocketInterrupted(socketLastError()))
                    continue;
                return kInvalidSocket;
            }
#ifdef _WIN32
            setTcpNoDelay(cfd);
            return cfd;
#else
            if (!verifyUnixPeerUid(cfd)) {
                closeSocket(cfd);
                continue;
            }
            return cfd;
#endif
        }
    }

    SocketHandle fd() const { return fd_; }
    bool valid() const { return validSocket(fd_); }

    void close() {
        closeSocket(fd_);
#ifdef _WIN32
        if (event_) {
            CloseHandle(event_);
            event_ = nullptr;
        }
#endif
    }

private:
    SocketHandle fd_ { kInvalidSocket };
#ifdef _WIN32
    HANDLE event_ { nullptr };
#endif
};

inline SocketHandle connectLocalStream(const Endpoint& ep, int connectTimeoutMs = 50) {
    ensureSocketsInitialized();
#ifdef _WIN32
    HANDLE ev = OpenEventA(SYNCHRONIZE, FALSE, ep.eventName.c_str());
    if (!ev)
        return kInvalidSocket;
    CloseHandle(ev);

    SocketHandle s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (!validSocket(s))
        return kInvalidSocket;
    if (!setNonBlocking(s)) {
        closeSocket(s);
        return kInvalidSocket;
    }
    setTcpNoDelay(s);
    int rc = ::connect(s, reinterpret_cast<const sockaddr*>(&ep.addr), ep.length);
    if (rc != 0) {
        int err = socketLastError();
        if (!isSocketInProgress(err)) {
            closeSocket(s);
            return kInvalidSocket;
        }
        PollFd pfd { s, POLLOUT, 0 };
        int prc = socketPoll(&pfd, 1, connectTimeoutMs);
        int soErr = 0;
        int soLen = sizeof(soErr);
        if (prc <= 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
            || getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&soErr), &soLen) != 0
            || soErr != 0) {
            closeSocket(s);
            return kInvalidSocket;
        }
    }
    return s;
#else
    (void)connectTimeoutMs;
    SocketHandle s = ::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (!validSocket(s))
        return kInvalidSocket;
    if (::connect(s, reinterpret_cast<const sockaddr*>(&ep.addr), ep.length) == 0
        && verifyUnixPeerUid(s)) {
        return s;
    }
    closeSocket(s);
    return kInvalidSocket;
#endif
}

enum class RecvFrameResult { GotFrame, Ignored, Empty };

class LocalDatagramServer {
public:
    LocalDatagramServer() = default;
    ~LocalDatagramServer() { close(); }
    LocalDatagramServer(const LocalDatagramServer&) = delete;
    LocalDatagramServer& operator=(const LocalDatagramServer&) = delete;

    bool bind(const Endpoint& ep) {
        close();
        ensureSocketsInitialized();
#ifdef _WIN32
        HANDLE ev = CreateEventA(nullptr, TRUE, TRUE, ep.eventName.c_str());
        if (!ev || GetLastError() == ERROR_ALREADY_EXISTS) {
            if (ev)
                CloseHandle(ev);
            return false;
        }
        SocketHandle s = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (!validSocket(s)) {
            CloseHandle(ev);
            return false;
        }
        setReuseAddr(s);
        if (!setNonBlocking(s)
            || ::bind(s, reinterpret_cast<const sockaddr*>(&ep.addr), ep.length) != 0) {
            closeSocket(s);
            CloseHandle(ev);
            return false;
        }
        fd_ = s;
        event_ = ev;
        return true;
#else
        SocketHandle s = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        int yes = 1;
        if (!validSocket(s) || setsockopt(s, SOL_SOCKET, SO_PASSCRED, &yes, sizeof(yes)) != 0
            || ::bind(s, reinterpret_cast<const sockaddr*>(&ep.addr), ep.length) != 0) {
            closeSocket(s);
            return false;
        }
        fd_ = s;
        return true;
#endif
    }

    RecvFrameResult recvFrame(Frame& out) const {
        if (!validSocket(fd_))
            return RecvFrameResult::Empty;
#ifdef _WIN32
        int n = ::recvfrom(fd_, reinterpret_cast<char*>(&out), static_cast<int>(sizeof(out)), 0,
                           nullptr, nullptr);
        if (n < 0) {
            int err = socketLastError();
            if (err == WSAECONNRESET)
                return RecvFrameResult::Ignored;
            return RecvFrameResult::Empty;
        }
        if (n != static_cast<int>(sizeof(out)))
            return RecvFrameResult::Ignored;
        return RecvFrameResult::GotFrame;
#else
        iovec io { &out, sizeof(out) };
        alignas(cmsghdr) char control[CMSG_SPACE(sizeof(ucred))] { };
        msghdr msg { };
        msg.msg_iov = &io;
        msg.msg_iovlen = 1;
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);
        ssize_t n = recvmsg(fd_, &msg, MSG_DONTWAIT);
        if (n < 0)
            return RecvFrameResult::Empty;
        const auto* c = CMSG_FIRSTHDR(&msg);
        if (n != static_cast<ssize_t>(sizeof(out)) || (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC))
            || !c || c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_CREDENTIALS
            || c->cmsg_len < CMSG_LEN(sizeof(ucred))
            || reinterpret_cast<const ucred*>(CMSG_DATA(c))->uid != getuid()) {
            return RecvFrameResult::Ignored;
        }
        return RecvFrameResult::GotFrame;
#endif
    }

    void close() {
        closeSocket(fd_);
#ifdef _WIN32
        if (event_) {
            CloseHandle(event_);
            event_ = nullptr;
        }
#endif
    }

private:
    SocketHandle fd_ { kInvalidSocket };
#ifdef _WIN32
    HANDLE event_ { nullptr };
#endif
};

class LocalDatagramClient {
public:
    LocalDatagramClient() = default;
    ~LocalDatagramClient() { close(); }
    LocalDatagramClient(const LocalDatagramClient&) = delete;
    LocalDatagramClient& operator=(const LocalDatagramClient&) = delete;

    bool open() {
        close();
        ensureSocketsInitialized();
#ifdef _WIN32
        SocketHandle s = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (!validSocket(s))
            return false;
        if (!setNonBlocking(s)) {
            closeSocket(s);
            return false;
        }
        fd_ = s;
        return true;
#else
        SocketHandle s = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (!validSocket(s))
            return false;
        fd_ = s;
        return true;
#endif
    }

    bool sendFrame(const Endpoint& ep, const Frame& frame) const {
        if (!validSocket(fd_))
            return false;
#ifdef _WIN32
        HANDLE ev = OpenEventA(SYNCHRONIZE, FALSE, ep.eventName.c_str());
        if (!ev)
            return false;
        CloseHandle(ev);
        int n = ::sendto(fd_, reinterpret_cast<const char*>(&frame),
                         static_cast<int>(sizeof(frame)), 0,
                         reinterpret_cast<const sockaddr*>(&ep.addr), ep.length);
        return n == static_cast<int>(sizeof(frame));
#else
        return ::sendto(fd_, &frame, sizeof(frame), MSG_NOSIGNAL,
                        reinterpret_cast<const sockaddr*>(&ep.addr), ep.length)
            == static_cast<ssize_t>(sizeof(frame));
#endif
    }

    void close() { closeSocket(fd_); }

private:
    SocketHandle fd_ { kInvalidSocket };
};
}

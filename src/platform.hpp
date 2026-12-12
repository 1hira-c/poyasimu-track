#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <shellapi.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace poya {

#ifdef _WIN32
using SocketHandle = SOCKET;
inline constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
using PollFd = WSAPOLLFD;
#else
using SocketHandle = int;
inline constexpr SocketHandle kInvalidSocket = -1;
using PollFd = pollfd;
#endif

inline bool validSocket(SocketHandle s) { return s != kInvalidSocket; }

inline void ensureSocketsInitialized() {
#ifdef _WIN32
    struct WsaGuard {
        bool ok { false };
        WsaGuard() {
            WSADATA data { };
            ok = (WSAStartup(MAKEWORD(2, 2), &data) == 0);
        }
        ~WsaGuard() {
            if (ok)
                WSACleanup();
        }
    };
    static WsaGuard guard;
    if (!guard.ok)
        throw std::runtime_error("WSAStartup failed");
#endif
}

inline void closeSocket(SocketHandle& s) {
    if (!validSocket(s))
        return;
#ifdef _WIN32
    closesocket(s);
#else
    close(s);
#endif
    s = kInvalidSocket;
}

inline bool setNonBlocking(SocketHandle s) {
    if (!validSocket(s))
        return false;
#ifdef _WIN32
    u_long mode = 1;
    return ioctlsocket(s, FIONBIO, &mode) == 0;
#else
    int flags = fcntl(s, F_GETFL, 0);
    if (flags < 0)
        return false;
    return fcntl(s, F_SETFL, flags | O_NONBLOCK) == 0;
#endif
}

inline void setReuseAddr(SocketHandle s) {
    int yes = 1;
#ifdef _WIN32
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&yes), sizeof(yes));
#else
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
#endif
}

inline void setTcpNoDelay(SocketHandle s) {
    int yes = 1;
#ifdef _WIN32
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&yes), sizeof(yes));
#else
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
#endif
}

inline int socketLastError() {
#ifdef _WIN32
    return WSAGetLastError();
#else
    return errno;
#endif
}

inline bool isSocketWouldBlock(int err) {
#ifdef _WIN32
    return err == WSAEWOULDBLOCK;
#else
    return err == EAGAIN || err == EWOULDBLOCK;
#endif
}

inline bool isSocketInterrupted(int err) {
#ifdef _WIN32
    return err == WSAEINTR;
#else
    return err == EINTR;
#endif
}

inline bool isSocketInProgress(int err) {
#ifdef _WIN32
    return err == WSAEWOULDBLOCK || err == WSAEINPROGRESS;
#else
    return err == EINPROGRESS || err == EWOULDBLOCK || err == EAGAIN;
#endif
}

inline std::string socketErrorMessage(int err) {
#ifdef _WIN32
    char buf[256] { };
    DWORD n = FormatMessageA(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
                             nullptr, static_cast<DWORD>(err), 0, buf, sizeof(buf) - 1, nullptr);
    while (n > 0 && (buf[n - 1] == '\r' || buf[n - 1] == '\n' || buf[n - 1] == ' '))
        buf[--n] = '\0';
    return n > 0 ? std::string(buf, n) : ("Winsock error " + std::to_string(err));
#else
    return std::strerror(err);
#endif
}

inline ptrdiff_t socketSend(SocketHandle s, const void* data, size_t len, bool nonBlocking = true) {
#ifdef _WIN32
    (void)nonBlocking;
    return static_cast<ptrdiff_t>(
        ::send(s, static_cast<const char*>(data), static_cast<int>(len), 0));
#else
    int flags = MSG_NOSIGNAL;
    if (nonBlocking)
        flags |= MSG_DONTWAIT;
    return static_cast<ptrdiff_t>(::send(s, data, len, flags));
#endif
}

inline ptrdiff_t socketRecv(SocketHandle s, void* data, size_t len, bool nonBlocking = true,
                            bool peek = false) {
#ifdef _WIN32
    (void)nonBlocking;
    int flags = peek ? MSG_PEEK : 0;
    return static_cast<ptrdiff_t>(
        ::recv(s, static_cast<char*>(data), static_cast<int>(len), flags));
#else
    int flags = 0;
    if (nonBlocking)
        flags |= MSG_DONTWAIT;
    if (peek)
        flags |= MSG_PEEK;
    return static_cast<ptrdiff_t>(::recv(s, data, len, flags));
#endif
}

inline SocketHandle socketAcceptNonBlocking(SocketHandle listenSock) {
#ifdef _WIN32
    SocketHandle c = ::accept(listenSock, nullptr, nullptr);
    if (validSocket(c)) {
        if (!setNonBlocking(c)) {
            closeSocket(c);
            return kInvalidSocket;
        }
    }
    return c;
#else
    return ::accept4(listenSock, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
#endif
}

inline int socketPoll(PollFd* fds, size_t count, int timeoutMs) {
    if (count == 0) {
        if (timeoutMs > 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(timeoutMs));
        return 0;
    }
#ifdef _WIN32
    return ::WSAPoll(fds, static_cast<ULONG>(count), timeoutMs);
#else
    return ::poll(fds, static_cast<nfds_t>(count), timeoutMs);
#endif
}

inline unsigned long currentProcessId() {
#ifdef _WIN32
    return static_cast<unsigned long>(GetCurrentProcessId());
#else
    return static_cast<unsigned long>(getpid());
#endif
}

inline void atomicReplaceFile(const std::filesystem::path& tmp, const std::filesystem::path& target) {
#ifdef _WIN32
    for (int attempt = 0; attempt < 10; ++attempt) {
        if (MoveFileExW(tmp.c_str(), target.c_str(),
                        MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
            return;
        }
        DWORD err = GetLastError();
        if (err != ERROR_SHARING_VIOLATION && err != ERROR_ACCESS_DENIED)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::filesystem::rename(tmp, target);
#else
    std::filesystem::rename(tmp, target);
#endif
}

inline void enableUtf8Console() {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);
#endif
}

inline void openUrlInBrowser(const std::string& url) {
#ifdef _WIN32
    (void)ShellExecuteA(nullptr, "open", url.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
#else
    pid_t pid = fork();
    if (pid < 0)
        return;
    if (pid == 0) {
        pid_t grandchild = fork();
        if (grandchild == 0) {
            int devNull = open("/dev/null", O_RDWR);
            if (devNull >= 0) {
                dup2(devNull, STDIN_FILENO);
                dup2(devNull, STDOUT_FILENO);
                dup2(devNull, STDERR_FILENO);
                if (devNull > STDERR_FILENO)
                    close(devNull);
            }
            execlp("xdg-open", "xdg-open", url.c_str(), nullptr);
            _exit(127);
        }
        _exit(0);
    }
    int status = 0;
    (void)waitpid(pid, &status, 0);
#endif
}

class ProcessLock {
public:
    explicit ProcessLock(const std::filesystem::path& lockFilePath) {
#ifdef _WIN32
        (void)lockFilePath;
        mutex_ = CreateMutexW(nullptr, FALSE, L"Local\\poyasimu-track-run-lock");
        if (!mutex_ || GetLastError() == ERROR_ALREADY_EXISTS) {
            if (mutex_) {
                CloseHandle(mutex_);
                mutex_ = nullptr;
            }
            throw std::runtime_error("Cannot take tracker worker lock");
        }
#else
        fd_ = open(lockFilePath.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
        if (fd_ < 0 || flock(fd_, LOCK_EX | LOCK_NB)) {
            if (fd_ >= 0) {
                close(fd_);
                fd_ = -1;
            }
            throw std::runtime_error("Cannot take tracker worker lock");
        }
#endif
    }

    ~ProcessLock() {
#ifdef _WIN32
        if (mutex_) {
            CloseHandle(mutex_);
            mutex_ = nullptr;
        }
#else
        if (fd_ >= 0) {
            close(fd_);
            fd_ = -1;
        }
#endif
    }

    ProcessLock(const ProcessLock&) = delete;
    ProcessLock& operator=(const ProcessLock&) = delete;

private:
#ifdef _WIN32
    HANDLE mutex_ { nullptr };
#else
    int fd_ { -1 };
#endif
};

}

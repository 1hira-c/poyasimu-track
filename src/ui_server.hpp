#pragma once

#include "simulator.hpp"
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <string>

namespace poya {

struct UiServerOptions {
    std::string host { "127.0.0.1" };
    uint16_t port { 8765 };
    std::filesystem::path configDir;
    std::filesystem::path uiDir;
    Endpoint telemetryEndpoint { defaultTelemetryEndpoint() };
    Endpoint controlEndpoint { defaultControlEndpoint() };
};

class UiServer {
public:
    explicit UiServer(UiServerOptions options = {});
    ~UiServer();
    UiServer(const UiServer&) = delete;
    UiServer& operator=(const UiServer&) = delete;

    void start();
    uint16_t boundPort() const { return boundPort_; }
    std::string url() const;

    void runLoop(const std::atomic<bool>& stopFlag);
    void stop();

private:
    UiServerOptions options_;
    SocketHandle listenFd_ { kInvalidSocket };
#ifdef _WIN32
    SocketHandle wakeupRecv_ { kInvalidSocket };
    SocketHandle wakeupSend_ { kInvalidSocket };
#else
    int wakeupFds_[2] { -1, -1 };
#endif
    uint16_t boundPort_ { 0 };

    void cleanup();
};

}

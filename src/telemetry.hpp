#pragma once

#include "settings.hpp"
#include "trigger_cal.hpp"
#include "wire.hpp"
#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace poya {

Endpoint defaultTelemetryEndpoint();
Endpoint defaultControlEndpoint();

struct TelemetrySnapshot {
    std::string source { "live" };
    std::string backend { "simulator" };
    std::string outputTarget;
    int64_t timestampMs { 0 };
    double uptimeS { 0.0 };
    double hz { 0.0 };

    bool runtimeConnected { false };
    bool hmdConnected { false };
    bool hmdValid { false };
    bool driverConnected { false };
    bool aligned { false };
    std::string mode { "tracking" };
    std::string posture { "lost" };
    bool recoveryActive { false };
    double recoveryProgress { 1.0 };
    uint64_t universe { 0 };
    uint64_t overlayReference { 0 };
    int handsMask { 3 };

    uint64_t samples { 0 };
    uint64_t lostHead { 0 };
    uint64_t missingLeft { 0 };
    uint64_t missingRight { 0 };
    uint64_t unsent { 0 };
    std::array<double, 3> maxStepM { };

    bool hasInput { false };
    Input input { };
    std::optional<std::array<float, 2>> triggers;

    std::optional<Bed> bed;
    Vec footward { 0, 0, 1 };
    Vec left { 1, 0, 0 };
    double floorY { 0.0 };

    bool hasSkeleton { false };
    Skeleton skeleton { };
    Vec skeletonForward { 0, 0, -1 };

    std::optional<SolverDiagnostics> solver;
    TriggerCalStatus calibration { };
    Settings settings { };
};

std::string classifyPosture(bool valid, bool upright, const std::optional<SolverDiagnostics>& diag,
                            bool holdActive = false);
JsonValue snapshotToJson(const TelemetrySnapshot& snap);
std::string snapshotToJsonLine(const TelemetrySnapshot& snap);

class TelemetryServer {
public:
    TelemetryServer();
    explicit TelemetryServer(Endpoint endpoint);
    ~TelemetryServer();
    TelemetryServer(const TelemetryServer&) = delete;
    TelemetryServer& operator=(const TelemetryServer&) = delete;

    size_t clientCount() const { return clients_.size(); }
    void publish(const std::function<std::string()>& buildLine,
                 std::chrono::steady_clock::time_point now);

private:
    struct Client {
        SocketHandle fd { kInvalidSocket };
        std::string pending;
        size_t offset { 0 };
        std::chrono::steady_clock::time_point pendingSince { };
    };

    Endpoint endpoint_;
    LocalStreamListener listener_;
    std::vector<Client> clients_;

    void acceptPending();
    void closeAll();
};

class TelemetryClient {
public:
    TelemetryClient();
    explicit TelemetryClient(Endpoint endpoint);
    ~TelemetryClient();
    TelemetryClient(const TelemetryClient&) = delete;
    TelemetryClient& operator=(const TelemetryClient&) = delete;

    SocketHandle fd() const { return fd_; }
    bool connected() const { return validSocket(fd_); }
    bool connectNonBlocking(std::chrono::steady_clock::time_point now);
    std::optional<std::string> pollLatestLine();
    void disconnect();

private:
    Endpoint endpoint_;
    SocketHandle fd_ { kInvalidSocket };
    std::string rxBuffer_;
    std::chrono::steady_clock::time_point retryAt_ { };
};

std::optional<std::string> fetchTelemetryOnce(const Endpoint& endpoint = defaultTelemetryEndpoint(),
                                              int timeoutMs = 500);

class ControlServer {
public:
    ControlServer();
    explicit ControlServer(Endpoint endpoint);
    ~ControlServer();
    ControlServer(const ControlServer&) = delete;
    ControlServer& operator=(const ControlServer&) = delete;

    void poll(const std::function<JsonValue(const JsonValue&)>& handler,
              std::chrono::steady_clock::time_point now);

private:
    struct Client {
        SocketHandle fd { kInvalidSocket };
        std::string rx;
        std::string tx;
        size_t txOffset { 0 };
        bool handled { false };
        std::chrono::steady_clock::time_point openedAt { };
    };

    Endpoint endpoint_;
    LocalStreamListener listener_;
    std::vector<Client> clients_;
};

std::optional<JsonValue> sendControlRequest(const JsonValue& request,
                                            const Endpoint& endpoint = defaultControlEndpoint(),
                                            int timeoutMs = 500);

}

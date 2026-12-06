#include "telemetry.hpp"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <numbers>
#include <poll.h>
#include <stdexcept>
#include <unistd.h>

namespace poya {

namespace {

using namespace std::chrono_literals;
constexpr size_t kMaxClients = 8;
constexpr size_t kMaxTelemetryLineBytes = 64 * 1024;
constexpr auto kSlowClientTimeout = 1000ms;
constexpr auto kReconnectDelay = 250ms;

JsonValue vecToJson(Vec v) {
    return JsonValue::array({ JsonValue(v.x), JsonValue(v.y), JsonValue(v.z) });
}

JsonValue quatToJson(Quat q) {
    return JsonValue::array({ JsonValue(q.w), JsonValue(q.x), JsonValue(q.y), JsonValue(q.z) });
}

JsonValue poseToJson(const Pose& p) {
    JsonValue obj = JsonValue::object();
    obj.set("p", vecToJson(p.p));
    obj.set("q", quatToJson(p.q));
    return obj;
}

bool verifyPeerUid(int fd) {
    ucred cred { };
    socklen_t len = sizeof(cred);
    return getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &len) == 0
        && len == sizeof(cred) && cred.uid == geteuid();
}

}

Endpoint defaultTelemetryEndpoint() {
    return Endpoint("poyasimu-track-telemetry-v1." + std::to_string(geteuid()));
}

Endpoint defaultControlEndpoint() {
    return Endpoint("poyasimu-track-control-v1." + std::to_string(geteuid()));
}

std::string classifyPosture(bool valid, bool upright, const std::optional<SolverDiagnostics>& diag,
                            bool holdActive) {
    if (!valid)
        return "lost";
    if (holdActive)
        return "calibration_hold";
    if (upright || !diag)
        return "calibration";
    if (diag->sitting)
        return "sitting";
    if (diag->side > 0)
        return "left_side";
    if (diag->side < 0)
        return "right_side";
    return "supine";
}

JsonValue snapshotToJson(const TelemetrySnapshot& snap) {
    JsonValue root = JsonValue::object();
    root.set("source", JsonValue(snap.source));
    root.set("backend", JsonValue(snap.backend));
    root.set("output_target", JsonValue(snap.outputTarget));
    root.set("timestamp_ms", JsonValue(snap.timestampMs));
    root.set("uptime_s", JsonValue(snap.uptimeS));
    root.set("hz", JsonValue(snap.hz));
    root.set("runtime_connected", JsonValue(snap.runtimeConnected));
    root.set("hmd_connected", JsonValue(snap.hmdConnected));
    root.set("hmd_valid", JsonValue(snap.hmdValid));
    root.set("driver_connected", JsonValue(snap.driverConnected));
    root.set("aligned", JsonValue(snap.aligned));
    root.set("mode", JsonValue(snap.mode));
    root.set("posture", JsonValue(snap.posture));
    root.set("recovery_active", JsonValue(snap.recoveryActive));
    root.set("recovery_progress", JsonValue(snap.recoveryProgress));
    root.set("universe", JsonValue(snap.universe));
    root.set("overlay_reference", JsonValue(snap.overlayReference));
    root.set("hands_mask", JsonValue(snap.handsMask));

    JsonValue counters = JsonValue::object();
    counters.set("samples", JsonValue(snap.samples));
    counters.set("lost_head", JsonValue(snap.lostHead));
    counters.set("missing_left", JsonValue(snap.missingLeft));
    counters.set("missing_right", JsonValue(snap.missingRight));
    counters.set("unsent", JsonValue(snap.unsent));
    counters.set("max_step_m",
                 JsonValue::array({ JsonValue(snap.maxStepM[0]), JsonValue(snap.maxStepM[1]),
                                    JsonValue(snap.maxStepM[2]) }));
    root.set("counters", std::move(counters));

    if (snap.hasInput) {
        JsonValue inObj = JsonValue::object();
        inObj.set("head", vecToJson(snap.input.head));
        inObj.set("head_right", vecToJson(snap.input.headRight));
        inObj.set("forward", vecToJson(snap.input.forward));
        JsonValue::Array handsArr;
        for (const auto& h : snap.input.hands)
            handsArr.push_back(h ? vecToJson(*h) : JsonValue(nullptr));
        inObj.set("hands", JsonValue(std::move(handsArr)));
        if (snap.triggers) {
            inObj.set("triggers",
                      JsonValue::array({ JsonValue((*snap.triggers)[0]), JsonValue((*snap.triggers)[1]) }));
        } else {
            inObj.set("triggers", JsonValue(nullptr));
        }
        root.set("input", std::move(inObj));
    } else {
        root.set("input", JsonValue(nullptr));
    }

    if (snap.bed) {
        JsonValue bedObj = JsonValue::object();
        bedObj.set("height_m", JsonValue(snap.bed->height));
        bedObj.set("curl", JsonValue(snap.bed->curl));
        bedObj.set("seated_eye_height_m", JsonValue(snap.bed->seatedEyeHeight));
        bedObj.set("pillow", vecToJson(snap.bed->pillow));
        bedObj.set("toe", vecToJson(snap.bed->toe));
        bedObj.set("footward", vecToJson(snap.footward));
        bedObj.set("left", vecToJson(snap.left));
        bedObj.set("floor_y", JsonValue(snap.floorY));
        root.set("bed", std::move(bedObj));
    } else {
        root.set("bed", JsonValue(nullptr));
    }

    if (snap.hasSkeleton) {
        JsonValue skelObj = JsonValue::object();
        skelObj.set("forward", vecToJson(snap.skeletonForward));
        skelObj.set("roll", JsonValue(snap.skeleton.roll));
        skelObj.set("sit", JsonValue(snap.skeleton.sit));
        static constexpr std::array<const char*, Count> kNodeNames {
            "head", "chest", "waist", "left_knee", "right_knee", "left_foot", "right_foot"
        };
        JsonValue nodesObj = JsonValue::object();
        for (size_t i = 0; i < Count; ++i)
            nodesObj.set(kNodeNames[i], poseToJson(snap.skeleton.nodes[i]));
        skelObj.set("nodes", std::move(nodesObj));
        root.set("skeleton", std::move(skelObj));
    } else {
        root.set("skeleton", JsonValue(nullptr));
    }

    if (snap.solver) {
        const auto& d = *snap.solver;
        JsonValue solObj = JsonValue::object();
        solObj.set("initialized", JsonValue(d.initialized));
        solObj.set("floor_y", JsonValue(d.floorY));
        solObj.set("seated_height", JsonValue(d.seatedHeight));
        solObj.set("normalized_h", JsonValue(d.normalizedHeadHeight));
        solObj.set("lateral_x", JsonValue(d.lateralX));
        solObj.set("anchor_x", JsonValue(d.anchorX));
        solObj.set("head_angle_rad", JsonValue(d.headRollAngle));
        solObj.set("head_angle_deg", JsonValue(d.headRollAngle * 180.0 / std::numbers::pi));
        solObj.set("minimum_shift", JsonValue(d.minimumShift));
        solObj.set("evidence", JsonValue(d.evidence));
        solObj.set("side", JsonValue(d.side));
        solObj.set("observed_side", JsonValue(d.observedSide));
        solObj.set("candidate_side", JsonValue(d.candidateSide));
        solObj.set("sitting", JsonValue(d.sitting));
        solObj.set("hand_supports", JsonValue(d.handSupports));
        solObj.set("roll", JsonValue(d.roll));
        solObj.set("knee_roll", JsonValue(d.kneeRoll));
        solObj.set("ankle_roll", JsonValue(d.ankleRoll));
        solObj.set("sit", JsonValue(d.sit));
        solObj.set("pivot", vecToJson(d.pivot));
        solObj.set("hip_base", vecToJson(d.hipBase));
        solObj.set("footward", vecToJson(d.footward));
        solObj.set("left", vecToJson(d.left));
        root.set("solver", std::move(solObj));
    } else {
        root.set("solver", JsonValue(nullptr));
    }

    root.set("calibration", triggerCalStatusToJson(snap.calibration));
    root.set("settings", settingsToJson(snap.settings));
    return root;
}

std::string snapshotToJsonLine(const TelemetrySnapshot& snap) {
    return dumpJson(snapshotToJson(snap)) + "\n";
}

TelemetryServer::TelemetryServer() : TelemetryServer(defaultTelemetryEndpoint()) { }

TelemetryServer::TelemetryServer(Endpoint endpoint) : endpoint_(std::move(endpoint)) {
    listenFd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (listenFd_ < 0)
        throw std::runtime_error("Cannot create telemetry socket");
    if (bind(listenFd_, reinterpret_cast<const sockaddr*>(&endpoint_.addr), endpoint_.length) != 0
        || listen(listenFd_, static_cast<int>(kMaxClients)) != 0) {
        close(listenFd_);
        listenFd_ = -1;
        throw std::runtime_error("Cannot bind telemetry socket");
    }
}

TelemetryServer::~TelemetryServer() { closeAll(); }

void TelemetryServer::closeAll() {
    for (auto& c : clients_) {
        if (c.fd >= 0)
            close(c.fd);
    }
    clients_.clear();
    if (listenFd_ >= 0) {
        close(listenFd_);
        listenFd_ = -1;
    }
}

void TelemetryServer::acceptPending() {
    if (listenFd_ < 0)
        return;
    while (true) {
        int cfd = accept4(listenFd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (cfd < 0) {
            if (errno == EINTR)
                continue;
            break;
        }
        if (clients_.size() >= kMaxClients || !verifyPeerUid(cfd)) {
            close(cfd);
            continue;
        }
        clients_.push_back(Client { cfd, {}, 0, {} });
    }
}

void TelemetryServer::publish(const std::function<std::string()>& buildLine,
                              std::chrono::steady_clock::time_point now) {
    acceptPending();
    if (clients_.empty())
        return;

    std::string line;
    bool lineBuilt = false;

    for (auto it = clients_.begin(); it != clients_.end();) {
        char probe;
        ssize_t rn = recv(it->fd, &probe, 1, MSG_DONTWAIT | MSG_PEEK);
        if (rn == 0 || (rn < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            close(it->fd);
            it = clients_.erase(it);
            continue;
        }

        if (it->pending.empty()) {
            if (!lineBuilt) {
                line = buildLine();
                if (line.empty() || line.back() != '\n')
                    line.push_back('\n');
                lineBuilt = true;
            }
            it->pending = line;
            it->offset = 0;
            it->pendingSince = now;
        }

        bool drop = false;
        while (it->offset < it->pending.size()) {
            ssize_t wn = send(it->fd, it->pending.data() + it->offset,
                              it->pending.size() - it->offset, MSG_DONTWAIT | MSG_NOSIGNAL);
            if (wn > 0) {
                it->offset += static_cast<size_t>(wn);
            } else if (wn < 0 && errno == EINTR) {
                continue;
            } else if (wn < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                if (now - it->pendingSince >= kSlowClientTimeout)
                    drop = true;
                break;
            } else {
                drop = true;
                break;
            }
        }

        if (drop) {
            close(it->fd);
            it = clients_.erase(it);
            continue;
        }

        if (it->offset >= it->pending.size()) {
            it->pending.clear();
            it->offset = 0;
        }
        ++it;
    }
}

TelemetryClient::TelemetryClient() : TelemetryClient(defaultTelemetryEndpoint()) { }

TelemetryClient::TelemetryClient(Endpoint endpoint) : endpoint_(std::move(endpoint)) { }

TelemetryClient::~TelemetryClient() { disconnect(); }

void TelemetryClient::disconnect() {
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
    rxBuffer_.clear();
}

bool TelemetryClient::connectNonBlocking(std::chrono::steady_clock::time_point now) {
    if (fd_ >= 0)
        return true;
    if (now < retryAt_)
        return false;

    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        retryAt_ = now + kReconnectDelay;
        return false;
    }
    if (connect(fd, reinterpret_cast<const sockaddr*>(&endpoint_.addr), endpoint_.length) != 0
        || !verifyPeerUid(fd)) {
        close(fd);
        retryAt_ = now + kReconnectDelay;
        return false;
    }
    fd_ = fd;
    rxBuffer_.clear();
    return true;
}

std::optional<std::string> TelemetryClient::pollLatestLine() {
    if (fd_ < 0)
        return std::nullopt;

    char buf[8192];
    size_t totalRead = 0;
    while (totalRead < 256 * 1024) {
        ssize_t n = recv(fd_, buf, sizeof(buf), MSG_DONTWAIT);
        if (n > 0) {
            rxBuffer_.append(buf, static_cast<size_t>(n));
            totalRead += static_cast<size_t>(n);
            if (rxBuffer_.size() > kMaxTelemetryLineBytes * 4) {
                auto lastNl = rxBuffer_.rfind('\n');
                if (lastNl == std::string::npos) {
                    disconnect();
                    return std::nullopt;
                }
                auto prevNl = lastNl > 0 ? rxBuffer_.rfind('\n', lastNl - 1) : std::string::npos;
                size_t start = prevNl == std::string::npos ? 0 : prevNl + 1;
                rxBuffer_ = rxBuffer_.substr(start);
            }
        } else if (n == 0) {
            disconnect();
            break;
        } else if (errno == EINTR) {
            continue;
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        } else {
            disconnect();
            break;
        }
    }

    auto lastNl = rxBuffer_.rfind('\n');
    if (lastNl == std::string::npos) {
        if (rxBuffer_.size() > kMaxTelemetryLineBytes)
            disconnect();
        return std::nullopt;
    }

    auto prevNl = lastNl > 0 ? rxBuffer_.rfind('\n', lastNl - 1) : std::string::npos;
    size_t lineStart = prevNl == std::string::npos ? 0 : prevNl + 1;
    size_t lineLen = lastNl - lineStart;
    if (lineLen > kMaxTelemetryLineBytes) {
        disconnect();
        return std::nullopt;
    }
    std::string latest = rxBuffer_.substr(lineStart, lineLen);
    rxBuffer_.erase(0, lastNl + 1);
    return latest;
}

std::optional<std::string> fetchTelemetryOnce(const Endpoint& endpoint, int timeoutMs) {
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0)
        return std::nullopt;

    if (connect(fd, reinterpret_cast<const sockaddr*>(&endpoint.addr), endpoint.length) != 0
        || !verifyPeerUid(fd)) {
        close(fd);
        return std::nullopt;
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    std::string buffer;
    while (true) {
        auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
            break;
        int remainMs = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        if (remainMs <= 0)
            remainMs = 1;

        pollfd pfd { fd, POLLIN, 0 };
        int rc = poll(&pfd, 1, remainMs);
        if (rc < 0) {
            if (errno == EINTR)
                continue;
            break;
        }
        if (rc == 0)
            break;

        char chunk[4096];
        ssize_t n = recv(fd, chunk, sizeof(chunk), 0);
        if (n <= 0) {
            if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
                continue;
            break;
        }
        buffer.append(chunk, static_cast<size_t>(n));
        if (auto nl = buffer.find('\n'); nl != std::string::npos) {
            close(fd);
            if (nl > kMaxTelemetryLineBytes)
                return std::nullopt;
            return buffer.substr(0, nl);
        }
        if (buffer.size() > kMaxTelemetryLineBytes)
            break;
    }

    close(fd);
    return std::nullopt;
}

ControlServer::ControlServer() : ControlServer(defaultControlEndpoint()) { }

ControlServer::ControlServer(Endpoint endpoint) : endpoint_(std::move(endpoint)) {
    listenFd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (listenFd_ < 0)
        throw std::runtime_error("Cannot create control socket");
    if (bind(listenFd_, reinterpret_cast<const sockaddr*>(&endpoint_.addr), endpoint_.length) != 0
        || listen(listenFd_, static_cast<int>(kMaxClients)) != 0) {
        close(listenFd_);
        listenFd_ = -1;
        throw std::runtime_error("Cannot bind control socket");
    }
}

ControlServer::~ControlServer() {
    for (auto& c : clients_) {
        if (c.fd >= 0)
            close(c.fd);
    }
    clients_.clear();
    if (listenFd_ >= 0) {
        close(listenFd_);
        listenFd_ = -1;
    }
}

void ControlServer::poll(const std::function<JsonValue(const JsonValue&)>& handler,
                         std::chrono::steady_clock::time_point now) {
    if (listenFd_ < 0)
        return;

    while (true) {
        int cfd = accept4(listenFd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (cfd < 0) {
            if (errno == EINTR)
                continue;
            break;
        }
        if (clients_.size() >= kMaxClients || !verifyPeerUid(cfd)) {
            close(cfd);
            continue;
        }
        clients_.push_back(Client { cfd, {}, {}, 0, false, now });
    }

    constexpr size_t kMaxCtrlBytes = 16 * 1024;
    for (auto it = clients_.begin(); it != clients_.end();) {
        bool drop = (now - it->openedAt > 1000ms);
        if (!drop && !it->handled) {
            char buf[4096];
            bool eof = false;
            while (true) {
                ssize_t n = recv(it->fd, buf, sizeof(buf), MSG_DONTWAIT);
                if (n > 0) {
                    it->rx.append(buf, static_cast<size_t>(n));
                    if (it->rx.size() > kMaxCtrlBytes) {
                        drop = true;
                        break;
                    }
                } else if (n == 0) {
                    eof = true;
                    break;
                } else if (errno == EINTR) {
                    continue;
                } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                } else {
                    drop = true;
                    break;
                }
            }
            if (!drop) {
                if (auto nl = it->rx.find('\n'); nl != std::string::npos) {
                    std::string line = it->rx.substr(0, nl);
                    it->handled = true;
                    JsonValue resp;
                    try {
                        resp = handler(parseJson(line));
                    } catch (const std::exception& e) {
                        resp = JsonValue::object();
                        resp.set("ok", JsonValue(false));
                        resp.set("error", JsonValue(e.what()));
                    }
                    it->tx = dumpJson(resp) + "\n";
                    it->txOffset = 0;
                } else if (eof) {
                    drop = true;
                }
            }
        }

        if (!drop && it->handled) {
            while (it->txOffset < it->tx.size()) {
                ssize_t wn = send(it->fd, it->tx.data() + it->txOffset,
                                  it->tx.size() - it->txOffset, MSG_DONTWAIT | MSG_NOSIGNAL);
                if (wn > 0) {
                    it->txOffset += static_cast<size_t>(wn);
                } else if (wn < 0 && errno == EINTR) {
                    continue;
                } else if (wn < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                    break;
                } else {
                    drop = true;
                    break;
                }
            }
            if (it->txOffset >= it->tx.size())
                drop = true;
        }

        if (drop) {
            close(it->fd);
            it = clients_.erase(it);
        } else {
            ++it;
        }
    }
}

std::optional<JsonValue> sendControlRequest(const JsonValue& request, const Endpoint& endpoint,
                                            int timeoutMs) {
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0)
        return std::nullopt;

    if (connect(fd, reinterpret_cast<const sockaddr*>(&endpoint.addr), endpoint.length) != 0
        || !verifyPeerUid(fd)) {
        close(fd);
        return std::nullopt;
    }

    std::string payload = dumpJson(request) + "\n";
    size_t sent = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);

    while (sent < payload.size()) {
        auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            close(fd);
            return std::nullopt;
        }
        int remainMs = std::max(1, static_cast<int>(
                                       std::chrono::duration_cast<std::chrono::milliseconds>(
                                           deadline - now)
                                           .count()));
        pollfd pfd { fd, POLLOUT, 0 };
        int rc = ::poll(&pfd, 1, remainMs);
        if (rc <= 0) {
            if (rc < 0 && errno == EINTR)
                continue;
            close(fd);
            return std::nullopt;
        }
        ssize_t wn = send(fd, payload.data() + sent, payload.size() - sent,
                          MSG_DONTWAIT | MSG_NOSIGNAL);
        if (wn > 0) {
            sent += static_cast<size_t>(wn);
        } else if (wn < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            continue;
        } else {
            close(fd);
            return std::nullopt;
        }
    }

    std::string rx;
    while (true) {
        auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
            break;
        int remainMs = std::max(1, static_cast<int>(
                                       std::chrono::duration_cast<std::chrono::milliseconds>(
                                           deadline - now)
                                           .count()));
        pollfd pfd { fd, POLLIN, 0 };
        int rc = ::poll(&pfd, 1, remainMs);
        if (rc <= 0) {
            if (rc < 0 && errno == EINTR)
                continue;
            break;
        }
        char buf[4096];
        ssize_t rn = recv(fd, buf, sizeof(buf), MSG_DONTWAIT);
        if (rn > 0) {
            rx.append(buf, static_cast<size_t>(rn));
            if (auto nl = rx.find('\n'); nl != std::string::npos) {
                close(fd);
                try {
                    return parseJson(std::string_view(rx.data(), nl));
                } catch (...) {
                    return std::nullopt;
                }
            }
            if (rx.size() > 64 * 1024)
                break;
        } else if (rn == 0) {
            break;
        } else if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
            continue;
        } else {
            break;
        }
    }

    close(fd);
    return std::nullopt;
}

}

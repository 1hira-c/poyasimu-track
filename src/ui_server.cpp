#include "ui_server.hpp"
#include "embedded_ui.hpp"
#include <algorithm>
#include <arpa/inet.h>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iterator>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace fs = std::filesystem;

namespace poya {

namespace {

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr size_t kMaxHeaderBytes = 16 * 1024;
constexpr size_t kMaxBodyBytes = 256 * 1024;
constexpr size_t kMaxSseBufferBytes = 256 * 1024;
constexpr size_t kMaxConnections = 32;

std::string toLower(std::string_view sv) {
    std::string out(sv);
    for (char& c : out)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

std::string trimWs(std::string_view sv) {
    size_t start = 0;
    while (start < sv.size() && (sv[start] == ' ' || sv[start] == '\t' || sv[start] == '\r'))
        ++start;
    size_t end = sv.size();
    while (end > start && (sv[end - 1] == ' ' || sv[end - 1] == '\t' || sv[end - 1] == '\r'))
        --end;
    return std::string(sv.substr(start, end - start));
}

std::string stripPortFromHost(std::string_view hostHeader) {
    std::string h = toLower(trimWs(hostHeader));
    if (h.empty())
        return {};
    if (h.front() == '[') {
        auto closeBracket = h.find(']');
        if (closeBracket == std::string::npos)
            return {};
        return h.substr(1, closeBracket - 1);
    }
    auto firstColon = h.find(':');
    auto lastColon = h.rfind(':');
    if (firstColon != std::string::npos && firstColon == lastColon)
        return h.substr(0, firstColon);
    return h;
}

bool isLoopbackHostName(std::string_view hostName) {
    return hostName == "127.0.0.1" || hostName == "localhost" || hostName == "::1";
}

bool isAllowedHostHeader(std::string_view hostHeader, std::string_view configuredHost) {
    if (hostHeader.empty())
        return true;
    std::string host = stripPortFromHost(hostHeader);
    return isLoopbackHostName(host) || host == toLower(configuredHost);
}

bool isAllowedOriginHeader(std::string_view originHeader, std::string_view configuredHost) {
    if (originHeader.empty())
        return true;
    std::string lower = toLower(trimWs(originHeader));
    if (lower == "null")
        return false;
    std::string_view rest = lower;
    if (rest.starts_with("http://"))
        rest.remove_prefix(7);
    else if (rest.starts_with("https://"))
        rest.remove_prefix(8);
    else
        return false;
    if (auto slash = rest.find('/'); slash != std::string_view::npos)
        rest = rest.substr(0, slash);
    std::string host = stripPortFromHost(rest);
    return isLoopbackHostName(host) || host == toLower(configuredHost);
}

std::string buildHttpResponse(int status, std::string_view statusText, std::string_view contentType,
                              std::string_view body) {
    std::ostringstream oss;
    oss << "HTTP/1.1 " << status << ' ' << statusText << "\r\n"
        << "Content-Type: " << contentType << "\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Cache-Control: no-store\r\n"
        << "Connection: close\r\n\r\n";
    std::string res = oss.str();
    res.append(body);
    return res;
}

std::string buildJsonResponse(int status, std::string_view statusText, const JsonValue& json) {
    return buildHttpResponse(status, statusText, "application/json; charset=utf-8",
                             dumpJson(json) + "\n");
}

std::string buildErrorResponse(int status, std::string_view statusText, std::string_view message) {
    JsonValue err = JsonValue::object();
    err.set("error", JsonValue(message));
    return buildJsonResponse(status, statusText, err);
}

std::optional<std::string> readUiDiskFile(const fs::path& uiDir, const char* filename) {
    std::ifstream in(uiDir / filename, std::ios::binary);
    if (!in)
        return std::nullopt;
    return std::string(std::istreambuf_iterator<char>(in), {});
}

struct HttpConn {
    int fd { -1 };
    std::string rx;
    std::string tx;
    size_t txOffset { 0 };
    bool isSse { false };
    bool closeAfterTx { false };
    bool requestHandled { false };
    Clock::time_point stalledSince { };
};

}

UiServer::UiServer(UiServerOptions options) : options_(std::move(options)) {
    if (options_.configDir.empty())
        options_.configDir = configDir();
}

UiServer::~UiServer() { cleanup(); }

void UiServer::cleanup() {
    if (listenFd_ >= 0) {
        close(listenFd_);
        listenFd_ = -1;
    }
    for (int& fd : wakeupFds_) {
        if (fd >= 0) {
            close(fd);
            fd = -1;
        }
    }
}

void UiServer::start() {
    if (listenFd_ >= 0)
        return;

    if (pipe2(wakeupFds_, O_NONBLOCK | O_CLOEXEC) != 0)
        throw std::runtime_error("Cannot create UI server wakeup pipe");

    addrinfo hints { };
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_PASSIVE;

    const std::string portStr = std::to_string(options_.port);
    addrinfo* res = nullptr;
    int rc = getaddrinfo(options_.host.empty() ? "127.0.0.1" : options_.host.c_str(),
                         portStr.c_str(), &hints, &res);
    if (rc != 0 || !res) {
        cleanup();
        throw std::runtime_error(std::string("Cannot resolve UI server address: ")
                                 + gai_strerror(rc));
    }

    int lastErr = 0;
    for (addrinfo* rp = res; rp; rp = rp->ai_next) {
        int fd = socket(rp->ai_family, rp->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC,
                        rp->ai_protocol);
        if (fd < 0) {
            lastErr = errno;
            continue;
        }
        int yes = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
        if (bind(fd, rp->ai_addr, rp->ai_addrlen) == 0 && listen(fd, 32) == 0) {
            sockaddr_storage bound { };
            socklen_t len = sizeof(bound);
            if (getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &len) == 0) {
                if (bound.ss_family == AF_INET)
                    boundPort_ = ntohs(reinterpret_cast<sockaddr_in*>(&bound)->sin_port);
                else if (bound.ss_family == AF_INET6)
                    boundPort_ = ntohs(reinterpret_cast<sockaddr_in6*>(&bound)->sin6_port);
            }
            listenFd_ = fd;
            break;
        }
        lastErr = errno;
        close(fd);
    }
    freeaddrinfo(res);

    if (listenFd_ < 0) {
        cleanup();
        throw std::runtime_error(std::string("Cannot bind UI server: ") + std::strerror(lastErr));
    }
}

std::string UiServer::url() const {
    const std::string& h = options_.host.empty() ? std::string("127.0.0.1") : options_.host;
    if (h.find(':') != std::string::npos && h.front() != '[')
        return "http://[" + h + "]:" + std::to_string(boundPort_);
    return "http://" + h + ":" + std::to_string(boundPort_);
}

void UiServer::stop() {
    if (wakeupFds_[1] >= 0) {
        char b = 1;
        (void)write(wakeupFds_[1], &b, 1);
    }
}

void UiServer::runLoop(const std::atomic<bool>& stopFlag) {
    if (listenFd_ < 0)
        start();

    Settings settings { };
    try {
        settings = loadSettings(options_.configDir);
    } catch (...) {
        settings = Settings { };
    }

    Simulator simulator(settings);
    simulator.syncTemplate(options_.configDir);
    TelemetryClient telemetry(options_.telemetryEndpoint);
    std::string sourcePref = "auto";
    std::optional<JsonValue> liveSnapshot;
    bool liveConnected = false;
    Clock::time_point lastLiveAt { };
    Clock::time_point lastSimTick = Clock::now();
    Clock::time_point lastSettingsReload = Clock::now();
    Clock::time_point lastSsePush = Clock::now() - 1s;

    std::vector<HttpConn> conns;

    auto buildSettingsResponsePayload = [&]() {
        JsonValue payload = JsonValue::object();
        payload.set("schema", schemaToJson());
        payload.set("values", settingsToJson(settings));
        payload.set("config_path", JsonValue(settingsFilePath(options_.configDir).string()));
        return payload;
    };

    auto buildStatePayload = [&]() {
        std::string activeSource = "simulator";
        JsonValue activeSnap = JsonValue(nullptr);
        if (sourcePref == "live") {
            activeSource = "live";
            if (liveConnected && liveSnapshot)
                activeSnap = *liveSnapshot;
        } else if (sourcePref == "auto" && liveConnected && liveSnapshot) {
            activeSource = "live";
            activeSnap = *liveSnapshot;
        } else {
            activeSource = "simulator";
            activeSnap = snapshotToJson(simulator.snapshot());
        }

        JsonValue root = JsonValue::object();
        root.set("active_source", JsonValue(activeSource));
        root.set("source_preference", JsonValue(sourcePref));
        root.set("live_connected", JsonValue(liveConnected));
        root.set("snapshot", std::move(activeSnap));
        root.set("simulator", simulator.stateToJson());
        return root;
    };

    auto queueSseBroadcast = [&](bool forceNow) {
        auto now = Clock::now();
        if (!forceNow && now - lastSsePush < 33ms)
            return;
        bool hasSse = false;
        for (const auto& c : conns) {
            if (c.isSse) {
                hasSse = true;
                break;
            }
        }
        if (!hasSse)
            return;

        lastSsePush = now;
        std::string event = "data: " + dumpJson(buildStatePayload()) + "\n\n";
        for (auto& c : conns) {
            if (!c.isSse)
                continue;
            if (c.tx.size() - c.txOffset + event.size() <= kMaxSseBufferBytes) {
                if (c.txOffset > 0 && c.txOffset == c.tx.size()) {
                    c.tx.clear();
                    c.txOffset = 0;
                }
                c.tx.append(event);
            }
        }
    };

    auto handleHttpRequest = [&](HttpConn& conn, std::string_view method, std::string_view path,
                                 std::string_view hostHdr, std::string_view originHdr,
                                 std::string_view body) {
        if (auto qpos = path.find('?'); qpos != std::string_view::npos)
            path = path.substr(0, qpos);

        if (method == "GET") {
            if (path == "/" || path == "/index.html" || path == "/style.css" || path == "/app.js") {
                const char* fname = (path == "/" || path == "/index.html") ? "index.html"
                    : path == "/style.css"                                 ? "style.css"
                                                                           : "app.js";
                const char* ctype = (path == "/" || path == "/index.html")
                    ? "text/html; charset=utf-8"
                    : path == "/style.css" ? "text/css; charset=utf-8"
                                           : "application/javascript; charset=utf-8";
                std::string content;
                if (!options_.uiDir.empty()) {
                    auto disk = readUiDiskFile(options_.uiDir, fname);
                    if (!disk) {
                        conn.tx = buildErrorResponse(404, "Not Found", "UI asset missing in --ui-dir");
                        conn.closeAfterTx = true;
                        return;
                    }
                    content = std::move(*disk);
                } else if (std::string_view(fname) == "index.html") {
                    content = std::string(embedded_ui::indexHtml());
                } else if (std::string_view(fname) == "style.css") {
                    content = std::string(embedded_ui::styleCss());
                } else {
                    content = std::string(embedded_ui::appJs());
                }
                conn.tx = buildHttpResponse(200, "OK", ctype, content);
                conn.closeAfterTx = true;
                return;
            }
            if (path == "/api/settings") {
                conn.tx = buildJsonResponse(200, "OK", buildSettingsResponsePayload());
                conn.closeAfterTx = true;
                return;
            }
            if (path == "/api/state") {
                conn.tx = buildJsonResponse(200, "OK", buildStatePayload());
                conn.closeAfterTx = true;
                return;
            }
            if (path == "/api/stream") {
                conn.isSse = true;
                conn.closeAfterTx = false;
                conn.tx = "HTTP/1.1 200 OK\r\n"
                          "Content-Type: text/event-stream\r\n"
                          "Cache-Control: no-cache\r\n"
                          "Connection: keep-alive\r\n\r\n"
                          "data: "
                    + dumpJson(buildStatePayload()) + "\n\n";
                return;
            }
            conn.tx = buildErrorResponse(404, "Not Found", "Unknown endpoint");
            conn.closeAfterTx = true;
            return;
        }

        if (method == "POST") {
            if (!isAllowedHostHeader(hostHdr, options_.host)
                || !isAllowedOriginHeader(originHdr, options_.host)) {
                conn.tx = buildErrorResponse(403, "Forbidden", "Forbidden Origin or Host header");
                conn.closeAfterTx = true;
                return;
            }

            try {
                JsonValue req = body.empty() ? JsonValue::object() : parseJson(body);
                if (path == "/api/settings") {
                    const JsonValue* valuesObj = req.find("values");
                    const JsonValue& patch = valuesObj ? *valuesObj : req;
                    Settings next = applySettingsPatch(settings, patch);
                    saveSettings(next, options_.configDir);
                    settings = next;
                    simulator.syncSettings(settings);
                    conn.tx = buildJsonResponse(200, "OK", buildSettingsResponsePayload());
                    conn.closeAfterTx = true;
                    queueSseBroadcast(true);
                    return;
                }
                if (path == "/api/settings/reset") {
                    std::optional<std::string_view> key;
                    if (const auto* k = req.find("key")) {
                        if (!k->isNull()) {
                            if (!k->isString())
                                throw std::invalid_argument("key must be a string");
                            key = k->asString();
                        }
                    }
                    Settings next = resetSetting(settings, key);
                    saveSettings(next, options_.configDir);
                    settings = next;
                    simulator.syncSettings(settings);
                    conn.tx = buildJsonResponse(200, "OK", buildSettingsResponsePayload());
                    conn.closeAfterTx = true;
                    queueSseBroadcast(true);
                    return;
                }
                if (path == "/api/simulator") {
                    if (const auto* pref = req.find("source_preference")) {
                        if (!pref->isString())
                            throw std::invalid_argument("source_preference must be a string");
                        const auto& p = pref->asString();
                        if (p != "auto" && p != "live" && p != "simulator")
                            throw std::invalid_argument("Invalid source_preference: " + p);
                        sourcePref = p;
                    }
                    simulator.applyControl(req, settings);
                    conn.tx = buildJsonResponse(200, "OK", buildStatePayload());
                    conn.closeAfterTx = true;
                    queueSseBroadcast(true);
                    return;
                }
                if (path == "/api/calibration") {
                    const bool targetLive = sourcePref == "live"
                        || (sourcePref == "auto" && liveConnected);
                    if (targetLive) {
                        auto ctrlResp = sendControlRequest(req, options_.controlEndpoint, 500);
                        if (!ctrlResp) {
                            conn.tx = buildErrorResponse(503, "Service Unavailable",
                                                         "Live tracker worker is not running");
                            conn.closeAfterTx = true;
                            return;
                        }
                        simulator.syncTemplate(options_.configDir);
                        const bool ok = ctrlResp->find("ok") && ctrlResp->find("ok")->isBool()
                            && ctrlResp->find("ok")->asBool();
                        conn.tx = buildJsonResponse(ok ? 200 : 400, ok ? "OK" : "Bad Request",
                                                    *ctrlResp);
                        conn.closeAfterTx = true;
                        return;
                    }
                    JsonValue resp = simulator.applyCalibrationAction(req, settings,
                                                                      options_.configDir);
                    const bool ok = resp.find("ok") && resp.find("ok")->isBool()
                        && resp.find("ok")->asBool();
                    conn.tx = buildJsonResponse(ok ? 200 : 400, ok ? "OK" : "Bad Request", resp);
                    conn.closeAfterTx = true;
                    queueSseBroadcast(true);
                    return;
                }
                conn.tx = buildErrorResponse(404, "Not Found", "Unknown endpoint");
                conn.closeAfterTx = true;
            } catch (const std::exception& e) {
                conn.tx = buildErrorResponse(400, "Bad Request", e.what());
                conn.closeAfterTx = true;
            }
            return;
        }

        conn.tx = buildErrorResponse(405, "Method Not Allowed", "Unsupported HTTP method");
        conn.closeAfterTx = true;
    };

    auto processConnectionRead = [&](HttpConn& conn) -> bool {
        char buf[8192];
        bool eof = false;
        while (true) {
            ssize_t n = recv(conn.fd, buf, sizeof(buf), MSG_DONTWAIT);
            if (n > 0) {
                conn.rx.append(buf, static_cast<size_t>(n));
                if (conn.rx.size() > kMaxHeaderBytes + kMaxBodyBytes) {
                    conn.tx = buildErrorResponse(413, "Payload Too Large", "Request too large");
                    conn.closeAfterTx = true;
                    conn.requestHandled = true;
                    return true;
                }
            } else if (n == 0) {
                eof = true;
                break;
            } else if (errno == EINTR) {
                continue;
            } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            } else {
                return false;
            }
        }

        if (conn.isSse)
            return !eof;

        if (conn.requestHandled)
            return true;

        auto hdrEnd = conn.rx.find("\r\n\r\n");
        if (hdrEnd == std::string::npos) {
            if (conn.rx.size() > kMaxHeaderBytes) {
                conn.tx = buildErrorResponse(431, "Request Header Fields Too Large",
                                             "Headers too large");
                conn.closeAfterTx = true;
                conn.requestHandled = true;
                return true;
            }
            return !eof;
        }

        std::string_view headerBlock(conn.rx.data(), hdrEnd);
        auto lineEnd = headerBlock.find("\r\n");
        std::string_view reqLine = lineEnd == std::string_view::npos
            ? headerBlock
            : headerBlock.substr(0, lineEnd);

        auto sp1 = reqLine.find(' ');
        auto sp2 = sp1 == std::string_view::npos ? std::string_view::npos : reqLine.find(' ', sp1 + 1);
        if (sp1 == std::string_view::npos || sp2 == std::string_view::npos) {
            conn.tx = buildErrorResponse(400, "Bad Request", "Malformed HTTP request line");
            conn.closeAfterTx = true;
            conn.requestHandled = true;
            return true;
        }

        std::string method(reqLine.substr(0, sp1));
        std::string path(reqLine.substr(sp1 + 1, sp2 - (sp1 + 1)));

        size_t contentLength = 0;
        std::string hostHdr;
        std::string originHdr;
        bool badLength = false;
        bool chunked = false;

        if (lineEnd != std::string_view::npos) {
            size_t pos = lineEnd + 2;
            while (pos < headerBlock.size()) {
                size_t next = headerBlock.find("\r\n", pos);
                std::string_view line = next == std::string_view::npos
                    ? headerBlock.substr(pos)
                    : headerBlock.substr(pos, next - pos);
                pos = next == std::string_view::npos ? headerBlock.size() : next + 2;
                auto colon = line.find(':');
                if (colon == std::string_view::npos)
                    continue;
                std::string name = toLower(trimWs(line.substr(0, colon)));
                std::string val = trimWs(line.substr(colon + 1));
                if (name == "content-length") {
                    try {
                        size_t parsedEnd = 0;
                        unsigned long long parsed = std::stoull(val, &parsedEnd);
                        if (parsedEnd != val.size() || parsed > kMaxBodyBytes)
                            badLength = true;
                        else
                            contentLength = static_cast<size_t>(parsed);
                    } catch (...) {
                        badLength = true;
                    }
                } else if (name == "transfer-encoding" && toLower(val).find("chunked") != std::string::npos) {
                    chunked = true;
                } else if (name == "host") {
                    hostHdr = std::move(val);
                } else if (name == "origin") {
                    originHdr = std::move(val);
                }
            }
        }

        if (chunked || badLength) {
            conn.tx = buildErrorResponse(badLength ? 413 : 400,
                                         badLength ? "Payload Too Large" : "Bad Request",
                                         chunked ? "Chunked encoding not supported" : "Invalid Content-Length");
            conn.closeAfterTx = true;
            conn.requestHandled = true;
            return true;
        }

        const size_t bodyStart = hdrEnd + 4;
        if (conn.rx.size() < bodyStart + contentLength)
            return !eof;

        std::string body = conn.rx.substr(bodyStart, contentLength);
        conn.rx.erase(0, bodyStart + contentLength);
        conn.requestHandled = true;
        handleHttpRequest(conn, method, path, hostHdr, originHdr, body);
        return true;
    };

    auto flushConnectionWrite = [&](HttpConn& conn, Clock::time_point now) -> bool {
        while (conn.txOffset < conn.tx.size()) {
            ssize_t wn = send(conn.fd, conn.tx.data() + conn.txOffset,
                              conn.tx.size() - conn.txOffset, MSG_DONTWAIT | MSG_NOSIGNAL);
            if (wn > 0) {
                conn.txOffset += static_cast<size_t>(wn);
                conn.stalledSince = { };
            } else if (wn < 0 && errno == EINTR) {
                continue;
            } else if (wn < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                if (conn.stalledSince == Clock::time_point { })
                    conn.stalledSince = now;
                else if (now - conn.stalledSince > 1500ms)
                    return false;
                return true;
            } else {
                return false;
            }
        }
        conn.tx.clear();
        conn.txOffset = 0;
        conn.stalledSince = { };
        return !conn.closeAfterTx;
    };

    while (!stopFlag.load(std::memory_order_relaxed)) {
        auto now = Clock::now();

        telemetry.connectNonBlocking(now);

        std::vector<pollfd> pfds;
        pfds.reserve(2 + conns.size() + (telemetry.connected() ? 1 : 0));
        pfds.push_back(pollfd { listenFd_, POLLIN, 0 });
        pfds.push_back(pollfd { wakeupFds_[0], POLLIN, 0 });
        const size_t telIdx = telemetry.connected() ? pfds.size() : size_t(-1);
        if (telemetry.connected())
            pfds.push_back(pollfd { telemetry.fd(), POLLIN, 0 });
        const size_t connStartIdx = pfds.size();
        for (const auto& c : conns) {
            short events = (!c.requestHandled || c.isSse) ? POLLIN : 0;
            if (c.txOffset < c.tx.size())
                events |= POLLOUT;
            pfds.push_back(pollfd { c.fd, events, 0 });
        }

        int prc = poll(pfds.data(), static_cast<nfds_t>(pfds.size()), 16);
        if (prc < 0 && errno == EINTR)
            continue;
        if (prc < 0)
            break;

        now = Clock::now();

        if (pfds[1].revents & POLLIN) {
            char drain[64];
            while (read(wakeupFds_[0], drain, sizeof(drain)) > 0) { }
            if (stopFlag.load(std::memory_order_relaxed))
                break;
        }

        if (pfds[0].revents & POLLIN) {
            while (true) {
                int cfd = accept4(listenFd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
                if (cfd < 0) {
                    if (errno == EINTR)
                        continue;
                    break;
                }
                if (conns.size() >= kMaxConnections) {
                    close(cfd);
                    continue;
                }
                conns.push_back(HttpConn { cfd, {}, {}, 0, false, false, false, {} });
            }
        }

        if (telIdx != size_t(-1) && (pfds[telIdx].revents & (POLLIN | POLLHUP | POLLERR))) {
            if (auto line = telemetry.pollLatestLine()) {
                try {
                    liveSnapshot = parseJson(*line);
                    liveConnected = true;
                    lastLiveAt = now;
                } catch (...) {
                }
            }
        }
        if (!telemetry.connected() || (liveConnected && now - lastLiveAt > 1500ms)) {
            liveConnected = false;
            liveSnapshot.reset();
        }

        if (now - lastSettingsReload >= 250ms) {
            lastSettingsReload = now;
            try {
                Settings disk = loadSettings(options_.configDir);
                if (disk != settings) {
                    settings = disk;
                    simulator.syncSettings(settings);
                }
            } catch (...) {
            }
        }

        double simElapsed = std::chrono::duration<double>(now - lastSimTick).count();
        if (simElapsed >= (1.0 / 60.0) * 0.8) {
            lastSimTick = now;
            const bool simNeeded = sourcePref == "simulator" || (sourcePref == "auto" && !liveConnected);
            if (simNeeded)
                simulator.step(std::min(simElapsed, 0.05), settings);
        }

        for (size_t i = 0; i < conns.size();) {
            bool keep = true;
            if (i + connStartIdx < pfds.size()) {
                short rev = pfds[i + connStartIdx].revents;
                if (rev & (POLLERR | POLLNVAL))
                    keep = false;
                if (keep && (rev & (POLLIN | POLLHUP)))
                    keep = processConnectionRead(conns[i]);
            }
            if (keep && conns[i].txOffset < conns[i].tx.size())
                keep = flushConnectionWrite(conns[i], now);
            if (!keep) {
                close(conns[i].fd);
                conns.erase(conns.begin() + static_cast<ptrdiff_t>(i));
                continue;
            }
            ++i;
        }

        queueSseBroadcast(false);
        for (size_t i = 0; i < conns.size();) {
            if (conns[i].txOffset < conns[i].tx.size() && !flushConnectionWrite(conns[i], now)) {
                close(conns[i].fd);
                conns.erase(conns.begin() + static_cast<ptrdiff_t>(i));
                continue;
            }
            ++i;
        }
    }

    for (auto& c : conns)
        close(c.fd);
    conns.clear();
}

}

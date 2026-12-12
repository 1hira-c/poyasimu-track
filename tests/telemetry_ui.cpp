#include "ui_server.hpp"
#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace fs = std::filesystem;
using namespace poya;
using namespace std::chrono_literals;

namespace {

void check(bool cond, const char* msg) {
    if (!cond)
        throw std::runtime_error(msg);
}

struct TempDir {
    fs::path path;
    TempDir() {
        path = fs::temp_directory_path()
            / ("poyasimu-ui-test-" + std::to_string(currentProcessId()));
        fs::remove_all(path);
        fs::create_directories(path);
    }
    ~TempDir() { fs::remove_all(path); }
};

SocketHandle connectTcp(uint16_t port) {
    ensureSocketsInitialized();
#ifdef _WIN32
    SocketHandle fd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
#else
    SocketHandle fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
#endif
    check(validSocket(fd), "create tcp socket");
    sockaddr_in addr { };
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    check(inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr) == 1, "inet_pton");
    check(::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0, "connect tcp");
    return fd;
}

struct HttpResponse {
    int status { 0 };
    std::string headers;
    std::string body;
};

HttpResponse httpRequest(uint16_t port, const std::string& method, const std::string& path,
                         const std::string& body = "", const std::string& extraHeaders = "") {
    SocketHandle fd = connectTcp(port);
    std::ostringstream req;
    req << method << ' ' << path << " HTTP/1.1\r\n"
        << "Host: 127.0.0.1:" << port << "\r\n";
    if (!body.empty()) {
        req << "Content-Type: application/json\r\n"
            << "Content-Length: " << body.size() << "\r\n";
    }
    req << extraHeaders << "Connection: close\r\n\r\n" << body;
    std::string rawReq = req.str();

    size_t sent = 0;
    while (sent < rawReq.size()) {
        ptrdiff_t n = socketSend(fd, rawReq.data() + sent, rawReq.size() - sent, false);
        check(n > 0, "send http request");
        sent += static_cast<size_t>(n);
    }

    std::string rawResp;
    char buf[4096];
    while (true) {
        PollFd pfd { fd, POLLIN, 0 };
        check(socketPoll(&pfd, 1, 2000) > 0, "poll http response");
        ptrdiff_t n = socketRecv(fd, buf, sizeof(buf), false);
        if (n <= 0)
            break;
        rawResp.append(buf, static_cast<size_t>(n));
    }
    closeSocket(fd);

    auto sep = rawResp.find("\r\n\r\n");
    check(sep != std::string::npos, "http response headers");
    HttpResponse resp;
    resp.headers = rawResp.substr(0, sep);
    resp.body = rawResp.substr(sep + 4);
    auto sp1 = resp.headers.find(' ');
    check(sp1 != std::string::npos, "status line");
    resp.status = std::stoi(resp.headers.substr(sp1 + 1, 3));
    return resp;
}

void testTelemetryIpc() {
    Endpoint ep("poyasimu-track-tel-test." + std::to_string(currentProcessId()));
    TelemetryServer server(ep);

    bool builtWithoutClients = false;
    server.publish([&] {
        builtWithoutClients = true;
        return "{}\n";
    },
                   std::chrono::steady_clock::now());
    check(!builtWithoutClients, "publish skips serialization when no clients connected");

    TelemetryClient client(ep);
    auto now = std::chrono::steady_clock::now();
    check(client.connectNonBlocking(now), "client connects non-blocking");

    TelemetrySnapshot snap;
    snap.source = "live";
    snap.hz = 60.0;
    snap.posture = "supine";
    server.publish([&] { return snapshotToJsonLine(snap); }, now);

    // Wait briefly until client readable
    PollFd pfd { client.fd(), POLLIN, 0 };
    check(socketPoll(&pfd, 1, 500) > 0, "telemetry client readable");
    auto line = client.pollLatestLine();
    check(line.has_value(), "received telemetry line");
    JsonValue parsed = parseJson(*line);
    check(parsed.find("source")->asString() == "live"
              && parsed.find("posture")->asString() == "supine",
          "telemetry JSON parsed");

    client.disconnect();
    std::atomic<bool> stopPub { false };
    std::thread pubThread([&] {
        while (!stopPub.load()) {
            server.publish([&] { return snapshotToJsonLine(snap); },
                           std::chrono::steady_clock::now());
            std::this_thread::sleep_for(10ms);
        }
    });
    auto once = fetchTelemetryOnce(ep, 1000);
    stopPub = true;
    pubThread.join();
    check(once.has_value() && parseJson(*once).find("hz")->asNumber() == 60.0,
          "fetchTelemetryOnce returns snapshot");
}

void testUiServerEndToEnd() {
    TempDir tmp;
    Endpoint telEp("poyasimu-track-ui-tel-test." + std::to_string(currentProcessId()));

    UiServer server(UiServerOptions { "127.0.0.1", 0, tmp.path, {}, telEp });
    server.start();
    const uint16_t port = server.boundPort();
    check(port > 0, "ephemeral UI server port bound");

    std::atomic<bool> stopFlag { false };
    std::thread uiThread([&] { server.runLoop(stopFlag); });

    struct Guard {
        std::atomic<bool>& flag;
        UiServer& srv;
        std::thread& t;
        ~Guard() {
            flag.store(true, std::memory_order_relaxed);
            srv.stop();
            if (t.joinable())
                t.join();
        }
    } guard { stopFlag, server, uiThread };

    auto html = httpRequest(port, "GET", "/");
    check(html.status == 200 && html.body.find("ぽやしみゅとらっく") != std::string::npos,
          "GET / returns embedded Japanese HTML");
    check(httpRequest(port, "GET", "/style.css").status == 200, "GET /style.css");
    check(httpRequest(port, "GET", "/app.js").status == 200, "GET /app.js");

    auto getSettings = httpRequest(port, "GET", "/api/settings");
    check(getSettings.status == 200, "GET /api/settings");
    JsonValue settingsResp = parseJson(getSettings.body);
    check(settingsResp.find("schema")->asArray().size() == settingSpecs().size(),
          "settings schema count");
    check(std::abs(settingsResp.find("values")->find("curl")->asNumber() - 0.45) < 1e-9,
          "default curl in settings");

    auto badOrigin = httpRequest(port, "POST", "/api/settings", R"({"values":{"curl":0.5}})",
                                 "Origin: https://evil.example\r\n");
    check(badOrigin.status == 403, "cross-origin POST rejected with 403");

    auto badVal = httpRequest(port, "POST", "/api/settings", R"({"values":{"curl":1.5}})");
    check(badVal.status == 400 && parseJson(badVal.body).find("error") != nullptr,
          "invalid setting rejected with 400");

    auto okPost = httpRequest(port, "POST", "/api/settings",
                              R"({"values":{"curl":0.62,"hands":"left"}})",
                              "Origin: http://127.0.0.1:" + std::to_string(port) + "\r\n");
    check(okPost.status == 200, "valid POST /api/settings accepted");
    Settings disk = loadSettings(tmp.path);
    check(std::abs(disk.curl - 0.62) < 1e-9 && disk.hands == HandsMode::Left,
          "POST /api/settings persisted to disk");

    auto resetOne = httpRequest(port, "POST", "/api/settings/reset", R"({"key":"curl"})");
    check(resetOne.status == 200, "POST /api/settings/reset");
    disk = loadSettings(tmp.path);
    check(std::abs(disk.curl - 0.45) < 1e-9 && disk.hands == HandsMode::Left,
          "single setting reset preserved hands=left");

    auto simCtrl = httpRequest(
        port, "POST", "/api/simulator",
        R"({"source_preference":"simulator","control_mode":"manual","manual":{"head_angle_deg":80,"head_x":0.13}})"
    );
    check(simCtrl.status == 200, "POST /api/simulator");

    auto stResp = httpRequest(port, "GET", "/api/state");
    check(stResp.status == 200, "GET /api/state");
    JsonValue stJson = parseJson(stResp.body);
    check(stJson.find("active_source")->asString() == "simulator"
              && stJson.find("snapshot")->find("skeleton") != nullptr,
          "state returns active simulator snapshot");

    // Verify SSE /api/stream delivers multiple data events
    SocketHandle sseFd = connectTcp(port);
    std::string sseReq = "GET /api/stream HTTP/1.1\r\nHost: 127.0.0.1:" + std::to_string(port)
        + "\r\n\r\n";
    check(socketSend(sseFd, sseReq.data(), sseReq.size(), false)
              == static_cast<ptrdiff_t>(sseReq.size()),
          "send SSE request");
    std::string sseData;
    auto sseDeadline = std::chrono::steady_clock::now() + 2s;
    int eventCount = 0;
    while (std::chrono::steady_clock::now() < sseDeadline && eventCount < 2) {
        PollFd pfd { sseFd, POLLIN, 0 };
        if (socketPoll(&pfd, 1, 200) > 0) {
            char chunk[8192];
            ptrdiff_t n = socketRecv(sseFd, chunk, sizeof(chunk), false);
            if (n <= 0)
                break;
            sseData.append(chunk, static_cast<size_t>(n));
            eventCount = 0;
            size_t pos = 0;
            while ((pos = sseData.find("data: ", pos)) != std::string::npos) {
                auto end = sseData.find("\n\n", pos);
                if (end == std::string::npos)
                    break;
                auto jsonStr = sseData.substr(pos + 6, end - (pos + 6));
                JsonValue ev = parseJson(jsonStr);
                check(ev.find("snapshot") != nullptr, "SSE event contains snapshot");
                ++eventCount;
                pos = end + 2;
            }
        }
    }
    closeSocket(sseFd);
    check(eventCount >= 2, "SSE stream delivered multiple events");

    // Verify live telemetry takeover in "auto" source mode
    TelemetryServer liveServer(telEp);
    check(httpRequest(port, "POST", "/api/simulator", R"({"source_preference":"auto"})").status
              == 200,
          "switch source preference back to auto");

    TelemetrySnapshot liveSnap;
    liveSnap.source = "live";
    liveSnap.hmdConnected = true;
    liveSnap.hmdValid = true;
    liveSnap.posture = "supine";
    liveSnap.hz = 60.0;
    bool switchedToLive = false;
    auto liveDeadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < liveDeadline) {
        liveServer.publish([&] { return snapshotToJsonLine(liveSnap); },
                           std::chrono::steady_clock::now());
        auto s = httpRequest(port, "GET", "/api/state");
        auto sj = parseJson(s.body);
        if (sj.find("live_connected")->asBool()
            && sj.find("active_source")->asString() == "live") {
            switchedToLive = true;
            break;
        }
        std::this_thread::sleep_for(25ms);
    }
    check(switchedToLive, "UI server switches automatically to live telemetry when active");
}

}

int main() {
    try {
        testTelemetryIpc();
        testUiServerEndToEnd();
        std::cout << "Telemetry IPC, HTTP/REST settings, simulator API and SSE tests passed.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}

#include "overlay.hpp"
#include <cerrno>
#include <iostream>
#include <stdexcept>

using namespace poya;
using namespace std::chrono_literals;

namespace {
void check(bool ok, const char* reason) {
    if (!ok)
        throw std::runtime_error(reason);
}
std::string readLine(int fd) {
    std::string line;
    char buffer[1024];
    while (!line.ends_with('\n')) {
        ssize_t n = recv(fd, buffer, sizeof(buffer), MSG_DONTWAIT);
        check(n > 0, "expected a complete message");
        line.append(buffer, n);
    }
    check(line.size() <= 16 * 1024 && line.find('\n') == line.size() - 1, "one v1 line");
    return line;
}
void ack(int fd) {
    check(send(fd, "\x06", 1, MSG_NOSIGNAL) == 1, "send ACK");
}
void checkClosed(int fd) {
    char byte;
    check(recv(fd, &byte, 1, MSG_DONTWAIT) == 0, "publisher released the connection");
    close(fd);
}
}

int main() {
    try {
        Endpoint endpoint("poyasimu-track-overlay-test." + std::to_string(getpid()));
        SkeletonOverlay overlay(endpoint);
        Skeleton body { };
        body.nodes[Head].p = { 3, 4, 5 };
        body.nodes[Chest].p = { 3, 3, 5 };
        body.nodes[Waist].p = { 3, 2, 5 };
        body.nodes[LeftKnee].p = { 2, 1, 5 };
        body.nodes[LeftFoot].p = { 2, 0, 5 };
        body.nodes[RightKnee].p = { 4, 1, 6 };
        body.nodes[RightFoot].p = { 4, 0, 6 };
        uint64_t reference = 41;
        auto tick = [&](auto elapsed, const Skeleton* pose) {
            overlay.update(pose, { 1, 0, 0 }, reference,
                           std::chrono::steady_clock::time_point{} + elapsed);
        };
        tick(0ms, &body);
        int listener = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        check(listener >= 0 && bind(listener, reinterpret_cast<sockaddr*>(&endpoint.addr),
                                    endpoint.length) == 0 && listen(listener, 1) == 0,
              "bind test viewer");
        tick(1s, &body);
        int peer = accept(listener, nullptr, nullptr);
        auto first = readLine(peer);
        for (const char* field : {
                 "\"version\":1,\"type\":\"frame\"", "\"reference\":41,", "\"anchor_m\":[3,4,5]",
                 "\"forward_xz\":[1,0]",
                 "{\"from_m\":[3,4,5],\"to_m\":[3,3,5],\"color\":\"green\"}",
                 "{\"from_m\":[3,3,5],\"to_m\":[3,2,5],\"color\":\"green\"}",
                 "{\"from_m\":[3,2,5],\"to_m\":[2,1,5],\"color\":\"cyan\"}",
                 "{\"from_m\":[2,1,5],\"to_m\":[2,0,5],\"color\":\"cyan\"}",
                 "{\"from_m\":[3,2,5],\"to_m\":[4,1,6],\"color\":\"orange\"}",
                 "{\"from_m\":[4,1,6],\"to_m\":[4,0,6],\"color\":\"orange\"}" })
            check(first.find(field) != first.npos, "metric skeleton topology and placement");
        ack(peer);
        tick(1017ms, &body);
        check(readLine(peer) == first, "keep a stationary skeleton visible");
        ++reference;
        body.nodes[Head].p.x = 3.5;
        tick(1033ms, &body);
        char byte;
        check(recv(peer, &byte, 1, MSG_DONTWAIT) < 0 && errno == EAGAIN, "wait for ACK");
        body.nodes[Head].p.x = 4;
        ack(peer);
        tick(1050ms, &body);
        auto latest = readLine(peer);
        check(latest.find("\"reference\":42,") != latest.npos
                  && latest.find("\"anchor_m\":[4,4,5]") != latest.npos,
              "resume with the latest sample");
        tick(1067ms, nullptr);
        ack(peer);
        tick(1083ms, &body);
        check(readLine(peer) == "{\"version\":1,\"type\":\"clear\"}\n", "clear a brief tracking loss");
        ack(peer);
        tick(1100ms, nullptr);
        checkClosed(peer);
        tick(1117ms, &body);
        peer = accept(listener, nullptr, nullptr);
        check(readLine(peer) == latest, "resume tracking");
        tick(1400ms, &body);
        checkClosed(peer);
        body.nodes[Head] = body.nodes[Chest];
        tick(2s, &body);
        peer = accept(listener, nullptr, nullptr);
        auto partial = readLine(peer);
        check(partial.find("\"type\":\"frame\"") != partial.npos
                  && partial.find("{\"from_m\":[3,3,5],\"to_m\":[3,3,5]") == partial.npos
                  && partial.find("{\"from_m\":[3,3,5],\"to_m\":[3,2,5]") != partial.npos,
              "keep the rest of the skeleton when one bone collapses");
        check(send(peer, "?", 1, MSG_NOSIGNAL) == 1, "send incorrect ACK");
        tick(2017ms, &body);
        checkClosed(peer);
        close(listener);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

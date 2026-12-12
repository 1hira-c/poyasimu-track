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
SocketHandle acceptPeer(const LocalStreamListener& listener) {
    for (int i = 0; i < 40; ++i) {
        SocketHandle peer = listener.accept();
        if (validSocket(peer))
            return peer;
        PollFd pfd { listener.fd(), POLLIN, 0 };
        (void)socketPoll(&pfd, 1, 10);
    }
    throw std::runtime_error("accept test viewer peer");
}
std::string readLine(SocketHandle fd) {
    std::string line;
    char buffer[1024];
    while (!line.ends_with('\n')) {
        PollFd pfd { fd, POLLIN, 0 };
        check(socketPoll(&pfd, 1, 200) > 0, "expected a complete message");
        ptrdiff_t n = socketRecv(fd, buffer, sizeof(buffer), true);
        check(n > 0, "expected a complete message");
        line.append(buffer, static_cast<size_t>(n));
    }
    check(line.size() <= 16 * 1024 && line.find('\n') == line.size() - 1, "one v1 line");
    return line;
}
void ack(SocketHandle fd) {
    check(socketSend(fd, "\x06", 1, true) == 1, "send ACK");
}
void checkClosed(SocketHandle& fd) {
    char byte;
    PollFd pfd { fd, POLLIN, 0 };
    (void)socketPoll(&pfd, 1, 200);
    check(socketRecv(fd, &byte, 1, true) == 0, "publisher released the connection");
    closeSocket(fd);
}
}

int main() {
    try {
        Endpoint endpoint("poyasimu-track-overlay-test." + std::to_string(currentProcessId()));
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
                           std::chrono::steady_clock::time_point {} + elapsed);
        };
        tick(0ms, &body);
        LocalStreamListener listener;
        check(listener.bind(endpoint, 1), "bind test viewer");
        tick(1s, &body);
        SocketHandle peer = acceptPeer(listener);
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
        check(socketRecv(peer, &byte, 1, true) < 0 && isSocketWouldBlock(socketLastError()),
              "wait for ACK");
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
        peer = acceptPeer(listener);
        check(readLine(peer) == latest, "resume tracking");
        tick(1400ms, &body);
        checkClosed(peer);
        body.nodes[Head] = body.nodes[Chest];
        tick(2s, &body);
        peer = acceptPeer(listener);
        auto partial = readLine(peer);
        check(partial.find("\"type\":\"frame\"") != partial.npos
                  && partial.find("{\"from_m\":[3,3,5],\"to_m\":[3,3,5]") == partial.npos
                  && partial.find("{\"from_m\":[3,3,5],\"to_m\":[3,2,5]") != partial.npos,
              "keep the rest of the skeleton when one bone collapses");
        check(socketSend(peer, "?", 1, true) == 1, "send incorrect ACK");
        tick(2017ms, &body);
        checkClosed(peer);
        listener.close();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

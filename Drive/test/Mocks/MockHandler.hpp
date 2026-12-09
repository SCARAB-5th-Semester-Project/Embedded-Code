#pragma once

#include "Messages.hpp"

#include <cstdio>

namespace drive::test {


// Receives dispatched messages on the comms task. Keep handlers short and non-blocking.
class MockHandler {
public:
    MockHandler() = default;

    void on(const comms::msg::SetSpeed& m, const comms::Header& h) {
        std::printf("SetSpeed: speed %.2f\n", (double)m.speed);
    }   
    void on(const comms::msg::ErrorMsg& m, const comms::Header& h) {
        std::printf("Error: faults %lu, limit %.2f, health %u\n", m.faults, (double)m.limit, m.health);
    }
    void on(const comms::msg::Heartbeat& m, const comms::Header& h) {
        std::printf("Heartbeat: uptime %lu ms, protocol version %u\n", m.uptimeMs, m.protocolVersion);
    }
    void onLinkLost() {
        std::printf("Link lost\n");
    }
    void onLinkRestored() {
        std::printf("Link restored\n");
    }

private:

};

}  // namespace drive::test
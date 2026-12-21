// PC test: g++ -std=c++17 -Wall -Wextra -I../src test_unitlink.cpp -o t && ./t
#include "UnitLink.hpp"
#include <cassert>
#include <cstdio>

using namespace unitlink;

static Command make(uint16_t sequence, uint32_t masterMs, float v, float w) {
    return {MAGIC, VERSION, Type::Command, 1, sequence, masterMs, masterMs + INPUT_DELAY_MS,
            pack(v), pack(w), 1};
}
static bool close(float a, float b) { return std::fabs(a - b) < 0.002f; }

int main() {
    // mixing
    assert(close(trackSpeed(0.5f, 0.0f, true), 0.5f));
    assert(close(trackSpeed(0.5f, 0.2f, true), 0.3f));  // turning left: left side slower
    assert(close(trackSpeed(0.5f, 0.2f, false), 0.7f));
    assert(close(trackSpeed(1.0f, 1.0f, false), 1.0f));

    // messages
    Command sent = make(1, 100, 0.5f, 0), got{};
    const auto* bytes = reinterpret_cast<const uint8_t*>(&sent);
    assert(decode(bytes, sizeof(sent), Type::Command, 1, got));
    assert(!decode(bytes, sizeof(sent), Type::Command, 2, got));
    assert(!decode(bytes, sizeof(sent) - 1, Type::Command, 1, got));

    // delay and clock offset: slave clock is 5000 ahead, travel 3 ms
    Follower slave;
    slave.accept(make(1, 100, 0.5f, 0), 5103, false);
    assert(!slave.update(5122).active);
    assert(slave.update(5123).active);

    // old and repeated are ignored, gaps are counted
    slave.accept(make(1, 100, -1.0f, 0), 5124, false);
    assert(close(slave.update(5200).forward, 0.5f));
    slave.accept(make(4, 160, 0.2f, 0), 5163, false);
    assert(slave.lost() == 2);

    // loss: stop, then a rebooted master is accepted again
    assert(!slave.update(5163 + LOSS_TIMEOUT_MS + 1).active);
    slave.accept(make(0, 7, 0.3f, 0), 9000, false);
    assert(slave.update(9000 + INPUT_DELAY_MS).active);

    // sequence and time wrap around
    Follower wrap;
    wrap.accept(make(65535, 0xFFFFFFF0u, 0.1f, 0), 0xFFFFFFF0u, true);
    wrap.accept(make(0, 4, 0.4f, 0), 4, true);
    assert(wrap.lost() == 0);
    assert(close(wrap.update(4 + INPUT_DELAY_MS).forward, 0.4f));

    // the master waits the same delay
    Follower master;
    master.accept(make(1, 100, 0.5f, 0), 100, true);
    assert(!master.update(119).active);
    assert(master.update(120).active);

    std::puts("all tests passed");
}

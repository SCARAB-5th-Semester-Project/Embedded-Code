#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <span>

#include "Concepts.hpp"
#include "MessageSet.hpp"
#include "Outbox.hpp"
#include "CommsTypes.hpp"

namespace drive::comms {

struct ControllerConfig {
    NodeId self;
    std::chrono::milliseconds linkTimeout{200};
    std::size_t maxRxPerPoll{16};
    std::size_t maxTxPerPoll{8};
};

// Usage: CommsController<UartComm, DriveHandler, Messages>
template <CommsTransport T, class Handler, class Set>
class CommsController;

template <CommsTransport T, class Handler, CommsMessage... Ms>
class CommsController<T, Handler, MessageSet<Ms...>> {
    using Clock = std::chrono::steady_clock;

public:
    CommsController(T& transport, Handler& handler, ControllerConfig cfg);

    // Thread-safe, call from any task. Never blocks on the wire. false = critical queue full.
    template <CommsMessage M>
        requires kContains<M, Ms...>
    bool send(NodeId dst, const M& m) { return outbox_.post(dst, m); }

    // Call from exactly ONE comms task, about every 1 ms: RX -> dispatch, TX flush, link watchdog.
    void poll();

    [[nodiscard]] Stats stats() const;  // rx/tx counters are only written by the poll task
    [[nodiscard]] bool linkUp() const noexcept { return linkUp_.load(std::memory_order_relaxed); }

private:
    void handlePacket(std::span<const std::byte> pkt);
    void flushTx();
    void checkLinkTimeout();

    T& transport_;
    Handler& handler_;
    ControllerConfig cfg_;
    Outbox<Ms...> outbox_;
    Stats stats_{};
    std::uint8_t seq_{};
    Clock::time_point lastRx_{};
    bool seenRx_{false};
    std::atomic<bool> linkUp_{false};
};

}  // namespace drive::comms

#include "CommsController.tpp"
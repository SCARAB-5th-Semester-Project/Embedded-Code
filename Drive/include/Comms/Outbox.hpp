#pragma once

#include <array>
#include <cstddef>
#include <mutex>

#include "Concepts.hpp"
#include "CommsTypes.hpp"

namespace drive::comms {

struct RawMessage {
    NodeId dst{};
    std::uint8_t type{};
    std::uint8_t len{};
    std::array<std::byte, kMaxPayload> data{};
};

namespace detail {
template <class M, class... Ms>
consteval std::size_t indexOf() {
    constexpr std::array<bool, sizeof...(Ms)> match{std::is_same_v<M, Ms>...};
    for (std::size_t i = 0; i < match.size(); ++i)
        if (match[i]) return i;
    return match.size();
}
}  // namespace detail

// Thread-safe async queue (any task may post; ONE task pops).
//  - Critical: bounded FIFO, never overwritten (drops NEWEST + counts if full).
//  - Others: one "latest value" slot per message type; a newer post replaces an unsent older one.
//  Pop order: Critical, then Normal, then BestEffort (round-robin within a class).
template <CommsMessage... Ms>
class Outbox {
public:
    struct Counters { std::uint32_t overwritten{}, critDropped{}; };

    template <CommsMessage M>
        requires kContains<M, Ms...>
    bool post(NodeId dst, const M& m);

    [[nodiscard]] bool pop(RawMessage& out);
    [[nodiscard]] Counters counters() const;

private:
    static constexpr std::size_t kCount = sizeof...(Ms);
    static constexpr std::size_t kCritDepth = 16;
    static constexpr std::array<Prio, kCount> kPrio{Ms::kPrio...};

    struct Slot { RawMessage raw{}; bool full{false}; };

    mutable std::mutex mtx_;
    std::array<RawMessage, kCritDepth> crit_{};
    std::size_t critHead_{}, critCount_{}, cursor_{};
    std::array<Slot, kCount> slots_{};
    Counters counters_{};
};

}  // namespace drive::comms

#include "Outbox.tpp"
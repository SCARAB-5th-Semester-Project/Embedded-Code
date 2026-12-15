#pragma once

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>

namespace drive::comms {

using NodeId = std::uint8_t;
inline constexpr NodeId kBroadcast = 0xFF;

enum class Prio : std::uint8_t {
    Critical,    // errors: FIFO, never overwritten
    Normal,      // setpoints/heartbeat: latest value wins, sent before best-effort
    BestEffort,  // sensor data: latest value wins, sent last
};

// Wire header (5 bytes, no padding). Both MCUs are ESP32-S3 so native byte order is fine.
struct Header {
    std::uint8_t dst;
    std::uint8_t src;
    std::uint8_t type;
    std::uint8_t seq;
    std::uint8_t len;
};
static_assert(sizeof(Header) == 5);

inline constexpr std::size_t kMaxPayload = 48;
inline constexpr std::size_t kCrcSize    = 2;
inline constexpr std::size_t kMaxPacket  = sizeof(Header) + kMaxPayload + kCrcSize;  // 55 B ~ 7 CAN frames

struct Stats {
    std::uint32_t rxOk{}, rxCrcErr{}, rxBad{}, rxUnknown{}, rxWrongNode{};
    std::uint32_t txOk{}, txFail{};
    std::uint32_t txOverwritten{};  // stale best-effort/normal messages replaced (expected under load)
    std::uint32_t critDropped{};    // CRITICAL messages lost because the queue was full (should be 0!)
};

template <class M, class... Ms>
inline constexpr bool kContains = (std::same_as<M, Ms> || ...);

}  // namespace drive::comms
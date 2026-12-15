#pragma once
#include <array>
#include <cstddef>
#include <span>

#include "driver/uart.h"
#include "concepts.hpp"
#include "Cobs.hpp"
#include "CommsTypes.hpp"

namespace drive::comms {

struct UartConfig {
    uart_port_t port{UART_NUM_1};
    int txPin{-1};
    int rxPin{-1};
    int baud{921600};
    int rxBufferBytes{2048};
    int txBufferBytes{2048};
};

// COBS-framed packets, 0x00 delimiter. Corrupt/oversized frames are dropped and the
// decoder resyncs on the next delimiter.
class UartComm {
public:
    explicit UartComm(const UartConfig& cfg);
    ~UartComm();
    UartComm(const UartComm&) = delete;
    UartComm& operator=(const UartComm&) = delete;

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] bool send(std::span<const std::byte> packet);
    [[nodiscard]] std::size_t receive(std::span<std::byte> out);

private:
    static constexpr std::size_t kMaxFrame = cobsMaxEncoded(kMaxPacket);

    uart_port_t port_;
    bool ok_{false};
    std::array<std::byte, kMaxFrame> frame_{};
    std::size_t frameLen_{};
    bool overflow_{false};
    std::array<std::uint8_t, 128> chunk_{};
    std::size_t chunkPos_{}, chunkLen_{};
};

static_assert(CommsTransport<UartComm>);

}  // namespace drive::comms
#pragma once
#include <cstddef>
#include <cstdint>
#include <span>

namespace drive::comms {
// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)
[[nodiscard]] std::uint16_t crc16(std::span<const std::byte> data) noexcept;
}
#pragma once
#include <cstddef>
#include <span>

#include "CommsTypes.hpp"

namespace drive::comms {

enum class PacketStatus { Ok, TooShort, BadCrc, BadLength };

// [Header][payload][crc16]. Returns total bytes written, 0 if `out` too small / payload too big.
[[nodiscard]] std::size_t encodePacket(const Header& hdr, std::span<const std::byte> payload,
                                       std::span<std::byte> out) noexcept;

// Validates CRC + length. `payload` points into `pkt`.
[[nodiscard]] PacketStatus decodePacket(std::span<const std::byte> pkt, Header& hdr,
                                        std::span<const std::byte>& payload) noexcept;

}  // namespace drive::comms
#pragma once

#include <cstddef>
#include <span>

namespace drive::comms {

[[nodiscard]] constexpr std::size_t cobsMaxEncoded(std::size_t n) noexcept { return n + n / 254 + 1; }

// Returns encoded size, or 0 if `out` is too small. Does NOT append the 0x00 delimiter.
[[nodiscard]] std::size_t cobsEncode(std::span<const std::byte> in, std::span<std::byte> out) noexcept;

// Returns decoded size, or 0 on malformed input / overflow. `in` excludes the delimiter.
[[nodiscard]] std::size_t cobsDecode(std::span<const std::byte> in, std::span<std::byte> out) noexcept;

}  // namespace drive::comms
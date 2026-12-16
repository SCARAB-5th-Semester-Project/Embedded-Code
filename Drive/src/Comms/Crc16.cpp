#include "Comms/Crc16.hpp"

namespace drive::comms {

std::uint16_t crc16(std::span<const std::byte> data) noexcept {
    std::uint16_t crc = 0xFFFF;
    for (const std::byte b : data) {
        crc ^= static_cast<std::uint16_t>(static_cast<std::uint8_t>(b)) << 8;
        for (int i = 0; i < 8; ++i)
            crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<std::uint16_t>(crc << 1);
    }
    return crc;
}

}  // namespace drive::comms
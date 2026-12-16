#include "Packet.hpp"

#include <cstdint>
#include <cstring>

#include "Comms/Crc16.hpp"

namespace drive::comms {

std::size_t encodePacket(const Header& hdr, std::span<const std::byte> payload,
                         std::span<std::byte> out) noexcept {
    if (payload.size() > kMaxPayload || out.size() < sizeof(Header) + payload.size() + kCrcSize) return 0;
    std::memcpy(out.data(), &hdr, sizeof hdr);
    if (!payload.empty()) std::memcpy(out.data() + sizeof hdr, payload.data(), payload.size());
    const std::size_t body = sizeof hdr + payload.size();
    const std::uint16_t crc = crc16(out.first(body));
    std::memcpy(out.data() + body, &crc, kCrcSize);
    return body + kCrcSize;
}

PacketStatus decodePacket(std::span<const std::byte> pkt, Header& hdr,
                          std::span<const std::byte>& payload) noexcept {
    if (pkt.size() < sizeof(Header) + kCrcSize) return PacketStatus::TooShort;
    const std::size_t body = pkt.size() - kCrcSize;
    std::uint16_t rxCrc;
    std::memcpy(&rxCrc, pkt.data() + body, kCrcSize);
    if (crc16(pkt.first(body)) != rxCrc) return PacketStatus::BadCrc;
    std::memcpy(&hdr, pkt.data(), sizeof hdr);
    if (hdr.len != body - sizeof hdr || hdr.len > kMaxPayload) return PacketStatus::BadLength;
    payload = pkt.subspan(sizeof hdr, hdr.len);
    return PacketStatus::Ok;
}

}  // namespace drive::comms
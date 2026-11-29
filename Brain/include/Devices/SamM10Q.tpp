#include "SamM10Q.hpp"

#include <algorithm>
#include <array>
#include <span>

namespace brain::devices {

template <drive::physical::RegisterDevice Dev>
std::expected<SamM10Q<Dev>, esp_err_t> SamM10Q<Dev>::create(Dev dev) {
    SamM10Q gps(std::move(dev));
    auto n = gps.bytesAvailable();    // presence check
    if (!n) return std::unexpected(n.error());
    return gps;
}

template <drive::physical::RegisterDevice Dev>
std::expected<uint16_t, esp_err_t> SamM10Q<Dev>::bytesAvailable() {
    std::array<uint8_t, 2> r{};
    const esp_err_t e = dev_.readRegisters(regBytesAvailable, r);
    if (e != ESP_OK) return std::unexpected(e);
    return static_cast<uint16_t>((r[0] << 8) | r[1]);
}

template <drive::physical::RegisterDevice Dev>
std::expected<bool, esp_err_t> SamM10Q<Dev>::poll(uint16_t maxBytes) {
    auto waiting = bytesAvailable();
    if (!waiting) return std::unexpected(waiting.error());

    uint16_t left = std::min(*waiting, maxBytes);
    bool updated = false;
    std::array<uint8_t, chunkBytes> buf{};
    while (left > 0) {
        const uint16_t n = std::min<uint16_t>(left, chunkBytes);
        const esp_err_t e = dev_.readRegisters(regDataStream, std::span{buf.data(), n});
        if (e != ESP_OK) return std::unexpected(e);
        for (uint16_t i = 0; i < n; i++) {
            if (parser_.feed(static_cast<char>(buf[i]))) updated = true;
        }
        left = static_cast<uint16_t>(left - n);
    }
    return updated;
}

} // namespace brain::devices

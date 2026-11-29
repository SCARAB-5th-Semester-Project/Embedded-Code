#include "Ds3231.hpp"

#include <array>
#include <span>

namespace brain::devices {

template <drive::physical::RegisterDevice Dev>
std::expected<Ds3231<Dev>, esp_err_t> Ds3231<Dev>::create(Dev dev) {
    // No ID register on this chip: a successful read of the status register is the presence check.
    uint8_t status = 0;
    const esp_err_t e = dev.readRegisters(regStatus, std::span{&status, 1});
    if (e != ESP_OK) return std::unexpected(e);
    return Ds3231(std::move(dev));
}

template <drive::physical::RegisterDevice Dev>
std::expected<DateTime, esp_err_t> Ds3231<Dev>::read() {
    std::array<uint8_t, 7> r{};
    const esp_err_t e = dev_.readRegisters(regSeconds, r);
    if (e != ESP_OK) return std::unexpected(e);

    DateTime t;
    t.second = bcdToBin(r[0] & 0x7F);
    t.minute = bcdToBin(r[1] & 0x7F);
    if (r[2] & hour12Mode) {                       // 12 h mode: bit5 = PM
        uint8_t h = bcdToBin(r[2] & 0x1F) % 12;
        t.hour = static_cast<uint8_t>((r[2] & 0x20) ? h + 12 : h);
    } else {
        t.hour = bcdToBin(r[2] & 0x3F);
    }
    // r[3] = day of week, not used
    t.day   = bcdToBin(r[4] & 0x3F);
    t.month = bcdToBin(r[5] & 0x1F);
    t.year  = static_cast<uint16_t>(2000 + bcdToBin(r[6]));
    return t;
}

template <drive::physical::RegisterDevice Dev>
esp_err_t Ds3231<Dev>::set(const DateTime& t) {
    const std::array<uint8_t, 7> r{
        binToBcd(t.second), binToBcd(t.minute), binToBcd(t.hour),  // bit6 = 0 -> 24 h mode
        1,                                                         // day of week, unused
        binToBcd(t.day), binToBcd(t.month), binToBcd(static_cast<uint8_t>(t.year % 100)),
    };
    esp_err_t e = dev_.writeRegisters(regSeconds, r);
    if (e != ESP_OK) return e;

    uint8_t status = 0;
    e = dev_.readRegisters(regStatus, std::span{&status, 1});
    if (e != ESP_OK) return e;
    status = static_cast<uint8_t>(status & ~statusOsf);
    return dev_.writeRegisters(regStatus, std::span{&status, 1});
}

template <drive::physical::RegisterDevice Dev>
std::expected<bool, esp_err_t> Ds3231<Dev>::lostPower() {
    uint8_t status = 0;
    const esp_err_t e = dev_.readRegisters(regStatus, std::span{&status, 1});
    if (e != ESP_OK) return std::unexpected(e);
    return (status & statusOsf) != 0;
}

template <drive::physical::RegisterDevice Dev>
std::expected<float, esp_err_t> Ds3231<Dev>::temperatureC() {
    std::array<uint8_t, 2> r{};
    const esp_err_t e = dev_.readRegisters(regTempMsb, r);
    if (e != ESP_OK) return std::unexpected(e);
    return static_cast<float>(static_cast<int8_t>(r[0])) + static_cast<float>(r[1] >> 6) * 0.25f;
}

} // namespace brain::devices

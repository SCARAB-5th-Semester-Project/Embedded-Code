#include "Pcf8574.hpp"

#include <span>

namespace brain::devices {

template <drive::physical::RegisterDevice Dev>
std::expected<Pcf8574<Dev>, esp_err_t> Pcf8574<Dev>::create(Dev dev, uint8_t inputMask) {
    Pcf8574 io(std::move(dev), inputMask);
    const esp_err_t e = io.writePort(0xFF);
    if (e != ESP_OK) return std::unexpected(e);
    return io;
}

template <drive::physical::RegisterDevice Dev>
esp_err_t Pcf8574<Dev>::writePort(uint8_t value) {
    value = static_cast<uint8_t>(value | inputMask_);
    const esp_err_t e = dev_.writeRegisters(value, std::span<const uint8_t>{});
    if (e == ESP_OK) outputs_ = value;
    return e;
}

template <drive::physical::RegisterDevice Dev>
esp_err_t Pcf8574<Dev>::writePin(uint8_t pin, bool high) {
    if (pin > 7) return ESP_ERR_INVALID_ARG;
    const uint8_t bit = static_cast<uint8_t>(1u << pin);
    return writePort(static_cast<uint8_t>(high ? (outputs_ | bit) : (outputs_ & ~bit)));
}

template <drive::physical::RegisterDevice Dev>
std::expected<uint8_t, esp_err_t> Pcf8574<Dev>::readPort() {
    uint8_t value = 0;
    const esp_err_t e = dev_.readRegisters(outputs_, std::span{&value, 1});
    if (e != ESP_OK) return std::unexpected(e);
    return value;
}

template <drive::physical::RegisterDevice Dev>
std::expected<bool, esp_err_t> Pcf8574<Dev>::readPin(uint8_t pin) {
    if (pin > 7) return std::unexpected(ESP_ERR_INVALID_ARG);
    auto port = readPort();
    if (!port) return std::unexpected(port.error());
    return ((*port >> pin) & 1) != 0;
}

} // namespace brain::devices

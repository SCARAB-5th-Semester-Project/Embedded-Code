#include "LM75A.hpp"

namespace drive::physical {

template <RegisterDevice Dev>
std::expected<LM75A<Dev>, esp_err_t>
LM75A<Dev>::create(Dev dev) {
    uint8_t id = 0;
    const esp_err_t e = dev.readRegisters(regProductId, std::span{&id, 1});
    if (e != ESP_OK) {
        return std::unexpected(e);
    }

    // Only the product nibble is checked, the die revision nibble may change.
    if ((id & 0xF0) != productIdNibble) {
        return std::unexpected(ESP_ERR_NOT_FOUND);
    }

    return LM75A<Dev>(std::move(dev));
}

template <RegisterDevice Dev>
std::expected<float, esp_err_t>
LM75A<Dev>::read() {
    std::array<uint8_t, 2> raw{};  // MSB first
    const esp_err_t e = dev_.readRegisters(regTemperature, raw);
    if (e != ESP_OK) {
        return std::unexpected(e);
    }

    // 9-bit two's complement in D15:D7: the arithmetic shift keeps the sign
    // and drops the undefined D6:D0.
    const auto word = static_cast<int16_t>((raw[0] << 8) | raw[1]);
    return static_cast<float>(word >> tempShift) * degPerLsb;
}

} // namespace drive::physical
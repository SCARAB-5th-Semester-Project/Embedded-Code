#include "SharedI2C.h"

#include "Monitor.h"
#include "tempConfig.hpp"

#include <optional>

namespace {

bool busCInitialized = false;

bool initializeBus(
    TwoWire& wire, uint8_t sdaPin, uint8_t sclPin, bool& initialized) {
    if (initialized) {
        return true;
    }

    if (!wire.begin(sdaPin, sclPin)) {
        return false;
    }

    if (!wire.setClock(100000)) {
        wire.end();
        return false;
    }

    wire.setTimeOut(50);
    initialized = true;
    return true;
}

} // namespace

namespace SharedI2C {

drive::physical::I2CBus* busA() {
    using drive::physical::I2CBus;

    // The first caller creates it, any other task waits for that
    static std::optional<I2CBus> bus = []() -> std::optional<I2CBus> {
        auto created = I2CBus::create(static_cast<gpio_num_t>(tempConfig::BUS_A_SDA_PIN),
                                      static_cast<gpio_num_t>(tempConfig::BUS_A_SCL_PIN), 1);
        if (!created) {
            Monitor.printf("I2C bus A failed to start: %s\n", esp_err_to_name(created.error()));
            return std::nullopt;
        }
        return std::optional<I2CBus>(std::in_place, std::move(*created));
    }();
    return bus ? &*bus : nullptr;
}

TwoWire& busC() {
    return Wire;
}

bool beginC() {
    return initializeBus(busC(), tempConfig::BUS_C_SDA_PIN, tempConfig::BUS_C_SCL_PIN, busCInitialized);
}

void reportC(Print& out) {
    const auto answers = [](uint8_t address) {
        busC().beginTransmission(address);
        return busC().endTransmission() == 0;
    };

    constexpr uint8_t OLED = 0x3C;
    bool expander = false;
    for (uint8_t address = 0x38; address <= 0x3F && !expander; ++address) {
        expander = address != OLED && answers(address);
    }
    const auto text = [](bool found) { return found ? "found" : "MISSING"; };
    out.printf("I2C C (SDA GPIO%u, SCL GPIO%u): OLED %s, buttons/DIP %s, GPS %s, clock %s\n",
               static_cast<unsigned int>(tempConfig::BUS_C_SDA_PIN),
               static_cast<unsigned int>(tempConfig::BUS_C_SCL_PIN),
               text(answers(OLED)), text(expander), text(answers(0x42)), text(answers(0x68)));
}

} // namespace SharedI2C

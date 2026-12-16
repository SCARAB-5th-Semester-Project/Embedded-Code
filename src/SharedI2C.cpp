#include "SharedI2C.h"

namespace {

bool busAInitialized = false;
// bool busBInitialized = false;

bool initializeBus(
    TwoWire& wire, uint8_t sdaPin, uint8_t sclPin, bool& initialized) {
    if (initialized) {
        return true;
    }

    if (!wire.begin(sdaPin, sclPin)) {
        return false;
    }

    if (!wire.setClock(400000)) {
        wire.end();
        return false;
    }

    wire.setTimeOut(50);
    initialized = true;
    return true;
}

} // namespace

namespace SharedI2C {

TwoWire& busA() {
    return Wire;
}

TwoWire& busB() {
    return Wire;
}

bool beginA() {
    return initializeBus(busA(), SDA_A_PIN, SCL_A_PIN, busAInitialized);
}

bool beginB() {
    return initializeBus(busA(), SDA_A_PIN, SCL_A_PIN, busAInitialized);
}

bool begin() {
    const bool readyA = beginA();
    const bool readyB = beginB();
    return readyA && readyB;
}

} // namespace SharedI2C

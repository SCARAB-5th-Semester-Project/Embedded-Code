#include "SamM10QArduino.h"

#include "SharedI2C.h"

#include <algorithm>

namespace brain {
namespace devices {

bool SamM10QArduino::begin() {
    if (!SharedI2C::beginC()) {
        return false;
    }

    wire = &SharedI2C::busC();

    uint8_t availableBytes[2];
    return readRegisters(regBytesAvailable, availableBytes, sizeof(availableBytes));
}

GpsPollResult SamM10QArduino::poll(uint16_t maxBytes) {
    if (wire == nullptr) {
        return GpsPollResult::Error;
    }

    uint8_t availableBytes[2];
    if (!readRegisters(regBytesAvailable, availableBytes, sizeof(availableBytes))) {
        return GpsPollResult::Error;
    }

    uint16_t remaining = static_cast<uint16_t>(
        (static_cast<uint16_t>(availableBytes[0]) << 8) | availableBytes[1]);
    remaining = std::min(remaining, maxBytes);
    if (remaining == 0) {
        return GpsPollResult::NoData;
    }

    bool updated = false;
    uint8_t buffer[chunkBytes];
    while (remaining > 0) {
        const uint8_t count = static_cast<uint8_t>(
            std::min<uint16_t>(remaining, chunkBytes));
        if (!readRegisters(regDataStream, buffer, count)) {
            return GpsPollResult::Error;
        }

        for (uint8_t i = 0; i < count; ++i) {
            if (parser.feed(static_cast<char>(buffer[i]))) {
                updated = true;
            }
        }
        remaining = static_cast<uint16_t>(remaining - count);
    }

    return updated ? GpsPollResult::Updated : GpsPollResult::NoData;
}

bool SamM10QArduino::readRegisters(
    uint8_t reg, uint8_t* data, size_t length) {
    if (wire == nullptr || data == nullptr || length == 0 || length > 255) {
        return false;
    }

    wire->beginTransmission(address);
    if (wire->write(reg) != 1) {
        wire->endTransmission();
        return false;
    }
    if (wire->endTransmission(false) != 0) {
        return false;
    }

    const size_t received = wire->requestFrom(
        address, static_cast<uint8_t>(length));
    if (received != length) {
        while (wire->available() > 0) {
            wire->read();
        }
        return false;
    }

    for (size_t i = 0; i < length; ++i) {
        const int value = wire->read();
        if (value < 0) {
            return false;
        }
        data[i] = static_cast<uint8_t>(value);
    }
    return true;
}

} // namespace devices
} // namespace brain

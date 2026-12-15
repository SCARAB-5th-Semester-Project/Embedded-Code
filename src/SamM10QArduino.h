#pragma once

#include <Arduino.h>
#include <Wire.h>

#include "NmeaParser.hpp"

namespace brain {
namespace devices {

enum class GpsPollResult {
    Error,
    NoData,
    Updated
};

class SamM10QArduino {
public:
    bool begin();
    GpsPollResult poll(uint16_t maxBytes = 512);

    const GpsFix& fix() const { return parser.fix(); }

private:
    bool readRegisters(uint8_t reg, uint8_t* data, size_t length);

    TwoWire* wire = nullptr;
    NmeaParser parser;

    static constexpr uint8_t address = 0x42;
    static constexpr uint8_t regBytesAvailable = 0xFD;
    static constexpr uint8_t regDataStream = 0xFF;
    static constexpr uint16_t chunkBytes = 32;
};

} // namespace devices
} // namespace brain

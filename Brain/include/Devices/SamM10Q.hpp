#pragma once

#include <cstdint>
#include <expected>
#include <utility>

#include <esp_err.h>

#include "NmeaParser.hpp"
#include "RegisterDevice.hpp"

namespace brain::devices {

// u-blox SAM-M10Q GPS over I2C ("DDC" in u-blox docs), address 0x42.
// The GPS fills an output buffer with NMEA text; we drain it:
//   register 0xFD..0xFE = how many bytes are waiting (big-endian)
//   register 0xFF       = the data stream itself
// Out of the box the M10 sends NMEA on I2C at 1 Hz, so no configuration is written. [unverified on hardware]
template <drive::physical::RegisterDevice Dev>
class SamM10Q {
public:
    static constexpr uint8_t defaultAddress = 0x42;

    static std::expected<SamM10Q<Dev>, esp_err_t> create(Dev dev);

    // Drains whatever the GPS has buffered (at most maxBytes) into the parser.
    // Call every ~100-500 ms. Returns true if the fix was updated.
    std::expected<bool, esp_err_t> poll(uint16_t maxBytes = 512);

    const GpsFix& fix() const { return parser_.fix(); }
    const NmeaParser& parser() const { return parser_; }

private:
    explicit SamM10Q(Dev dev) : dev_(std::move(dev)) {}

    std::expected<uint16_t, esp_err_t> bytesAvailable();

    Dev        dev_;
    NmeaParser parser_;

    static constexpr uint8_t regBytesAvailable = 0xFD;
    static constexpr uint8_t regDataStream     = 0xFF;
    static constexpr uint16_t chunkBytes       = 32;
};
// DATASHEET: u-blox SAM-M10Q integration manual, "I2C interface" (DDC)

} // namespace brain::devices

#include "SamM10Q.tpp"

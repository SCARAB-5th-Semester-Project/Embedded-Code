#pragma once

#include <cstdint>
#include <expected>
#include <utility>

#include <esp_err.h>

#include "Portable.hpp"
#include "RegisterDevice.hpp"

namespace brain::devices {

// MMC34160PJ 3-axis magnetometer, the chip on the Digilent PMOD CMPS2. I2C address 0x30 (fixed).
// Templated on the register transport like Drive's LM75A, so it can run against a fake on the PC.
//
// The chip has a built-in trick against its own offset: a SET pulse magnetises the sensor one way,
// a RESET pulse the other way. Field reads +H after SET and -H after RESET, while the offset stays
// the same, so  offset = (afterSet + afterReset) / 2.  create() measures it once; call
// refreshOffset() now and then (it drifts with temperature).
//
// Register map from the MMC34160PJ datasheet. [unverified on hardware]
template <drive::physical::RegisterDevice Dev>
class Mmc34160 {
public:
    static constexpr uint8_t defaultAddress = 0x30;

    // Checks the product ID, then measures the offset.
    static std::expected<Mmc34160<Dev>, esp_err_t> create(Dev dev);

    // One measurement, offset removed, in gauss (Earth's field is ~0.25..0.65 G).
    // Takes ~8 ms (16-bit mode).
    std::expected<Vector3, esp_err_t> readGauss();

    // Re-measures the SET/RESET offset (~110 ms).
    esp_err_t refreshOffset();

private:
    explicit Mmc34160(Dev dev) : dev_(std::move(dev)) {}

    esp_err_t pulse(uint8_t setOrReset);                    // REFILL cap, then SET or RESET
    std::expected<Vector3, esp_err_t> measureRawCounts();   // counts, still centred on 32768

    Dev     dev_;
    Vector3 offsetCounts_{};

    static constexpr uint8_t regXoutLow  = 0x00;  // X, Y, Z: LSB first, 6 bytes
    static constexpr uint8_t regStatus   = 0x06;  // bit0 = measurement done
    static constexpr uint8_t regControl0 = 0x07;
    static constexpr uint8_t regControl1 = 0x08;  // bits 1:0 = output resolution, 00 = 16 bit
    static constexpr uint8_t regProductId = 0x20;

    static constexpr uint8_t productId   = 0x06;
    static constexpr uint8_t ctrlTakeMeasurement = 0x01;
    static constexpr uint8_t ctrlSet     = 0x20;
    static constexpr uint8_t ctrlReset   = 0x40;
    static constexpr uint8_t ctrlRefill  = 0x80;  // charge the capacitor used for SET/RESET
    static constexpr uint8_t statusMeasDone = 0x01;
};
// DATASHEET: MEMSIC MMC34160PJ (and the Digilent PMOD CMPS2 reference manual)

} // namespace brain::devices

#include "Mmc34160.tpp"

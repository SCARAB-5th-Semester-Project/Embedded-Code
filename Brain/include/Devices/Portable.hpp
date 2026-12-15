#pragma once

// Plain math shared by the device drivers. No ESP-IDF includes, so it builds and tests on a PC
// (see test/test_portable.cpp).

#include <cmath>
#include <cstdint>

namespace brain::devices {

struct Vector3 {
    float x = 0, y = 0, z = 0;
};

// ---- DS3231: the chip stores time as BCD (each decimal digit in 4 bits: 59 -> 0x59) ----
constexpr uint8_t bcdToBin(uint8_t bcd) { return static_cast<uint8_t>((bcd >> 4) * 10 + (bcd & 0x0F)); }
constexpr uint8_t binToBcd(uint8_t bin) { return static_cast<uint8_t>(((bin / 10) << 4) | (bin % 10)); }

// ---- HC-SR04: Echo stays high for the time the sound took to go out AND come back ----
constexpr float kSpeedOfSoundCmPerUs = 0.0343f;  // 343 m/s at ~20 C
constexpr float cmFromEchoUs(uint32_t echoUs) { return static_cast<float>(echoUs) * kSpeedOfSoundCmPerUs / 2.0f; }

// ---- MMC34160PJ (PMOD CMPS2): 16-bit unsigned output, 32768 = zero field, 2048 counts per gauss ----
constexpr int32_t kMmcZero         = 32768;
constexpr float   kMmcCountsPerGauss = 2048.0f;
constexpr float   mmcCountsToGauss(int32_t counts) { return static_cast<float>(counts) / kMmcCountsPerGauss; }

// Compass heading from the horizontal field, in degrees 0..360 (0 = sensor +X axis points north).
// Only correct when the sensor is level, and only after hard-iron calibration (subtract the
// offsets the vehicle's own metal and motors add). Which way is "forward" depends on how it's mounted.
inline float headingDeg(float x, float y) {
    float deg = std::atan2(y, x) * 57.2957795f;
    if (deg < 0) deg += 360.0f;
    return deg;
}

} // namespace brain::devices

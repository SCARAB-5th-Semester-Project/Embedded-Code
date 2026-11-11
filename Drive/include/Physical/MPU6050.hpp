#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>
#include <utility>

#include <esp_err.h>

#include "RegisterDevice.hpp"

namespace drive::physical {

struct Vector3 {
    float x;
    float y;
    float z;
};

struct ImuSample {
    Vector3 accel_g;   // acceleration in g
    Vector3 gyro_dps;  // angular rate in degrees/second
};

// Templated on the register transport so it can run against the real
// I2CDevice on target and an in-memory fake on the host.
template <RegisterDevice Dev>
class MPU6050 {
public:

    static constexpr uint8_t defaultAddress = 0x68;

    // Checks WHO_AM_I and wakes the chip from sleep.
    static std::expected<MPU6050<Dev>, esp_err_t> create(Dev dev);

    // Reads accel + gyro in a single burst (default ranges: ±2 g, ±250 °/s).
    std::expected<ImuSample, esp_err_t> read();

private:
    explicit MPU6050(Dev dev) : dev_(std::move(dev)) {}
    
    Dev dev_;

    static constexpr uint8_t regWhoAmI     = 0x75; // 0x68 expected
    static constexpr uint8_t regPwrMgmt1   = 0x6B; // DEVICE_RESET|SLEEP|CYCLE|-|TEMP_DIS|CLKSEL[2:0]
    static constexpr uint8_t regAccelXoutH = 0x3B; // ACCEL_XOUT_H, 0x3C is XOUT_L, then YOUT_H... ACCEL_ZOUT_L at 0x40 
    static constexpr uint8_t regGyroConfig  = 0x1B;
    static constexpr uint8_t regAccelConfig = 0x1C;

    static constexpr uint8_t expectedWhoAmI = 0x68;
    static constexpr uint8_t defaultAccelRange = 0; // ±2 g
    static constexpr uint8_t defaultGyroRange  = 0; // ±250 °/s

    
    // Shitty design, possibly, but cba redoing it for like the third time:
    struct AccelRangeConfig {
        uint8_t afsSel;
        float fullScaleG;
        float lsbPerG;
    };

    static constexpr std::array<AccelRangeConfig, 4> accelRanges{{
        // AFS_SEL, range[g], sensitivity[LSB/g]
        {0,  2.0f, 16384.0f},
        {1,  4.0f,  8192.0f},
        {2,  8.0f,  4096.0f},
        {3, 16.0f,  2048.0f},
    }}; // from data sheet

    struct GyroRangeConfig {
        uint8_t fsSel;
        float fullScaleDps;
        float lsbPerDps;
    };
    static constexpr std::array<GyroRangeConfig, 4> gyroRanges{{
        // FS_SEL, range[dps], sensitivity[LSB/(°/s)]
        {0,  250.0f, 131.0f},
        {1,  500.0f,  65.5f},
        {2, 1000.0f,  32.8f},
        {3, 2000.0f,  16.4f},
    }}; // from data sheet


};
// DATASHEET for the registers:
// https://www.invensense.tdk.com/download-resource/rm-mpu-6000a-00-mpu-6000-and-mpu-6050-register-map-and-descriptions

} // namespace drive::physical

#include "MPU6050.tpp" // fix of linker error, has to be like this :(
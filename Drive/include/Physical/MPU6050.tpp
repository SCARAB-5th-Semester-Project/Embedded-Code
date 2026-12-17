#include "MPU6050.hpp"

// Normally would be in src/Physical/ as a .cpp file but templates link in some funny way so this is the way
namespace drive::physical {

// care, a static function
template <RegisterDevice Dev>
std::expected<MPU6050<Dev>, esp_err_t>
MPU6050<Dev>::create(Dev&& dev) {
    uint8_t id = 0;
    esp_err_t e = dev.readRegisters(regWhoAmI, std::span{&id, 1});
    if (e != ESP_OK) {
        return std::unexpected(e);
    }

    // Same registers and scaling: MPU-6050, MPU-6500, MPU-9250, MPU-9255, ICM-20689 type
    if (id != expectedWhoAmI && id != 0x70 && id != 0x71 && id != 0x73 && id != 0x98) {
        return std::unexpected(ESP_ERR_NOT_FOUND);
    }

    const uint8_t wake = 0x00;  // clear SLEEP bit
    e = dev.writeRegisters(regPwrMgmt1, std::span{&wake, 1});
    if (e != ESP_OK) {
        return std::unexpected(e);
    }

    constexpr uint8_t accelConfig = static_cast<uint8_t>(defaultAccelRange) << 3;
    constexpr uint8_t gyroConfig  = static_cast<uint8_t>(defaultGyroRange) << 3;
    e = dev.writeRegisters(regAccelConfig, std::span{&accelConfig, size_t{1}});
    if (e != ESP_OK) {
        return std::unexpected(e);
    }
    e = dev.writeRegisters(regGyroConfig, std::span{&gyroConfig, size_t{1}});
    if (e != ESP_OK) {
        return std::unexpected(e);
    }



    return MPU6050(std::move(dev));
}

template <RegisterDevice Dev>
std::expected<ImuSample, esp_err_t> 
MPU6050<Dev>::read() {
    std::array<uint8_t, 14> raw{};  // accel(6) temp(2) gyro(6)
    esp_err_t e = dev_.readRegisters(regAccelXoutH, raw);
    if (e != ESP_OK) {
        return std::unexpected(e);
    }

    auto s16 = [&raw](size_t i) {
        return static_cast<int16_t>((raw[i] << 8) | raw[i + 1]);
    };

    constexpr float accelLsbPerG  = accelRanges[defaultAccelRange].lsbPerG;
    constexpr float gyroLsbPerDps = gyroRanges[defaultGyroRange].lsbPerDps;
    static_assert(
        accelRanges[defaultAccelRange].afsSel == defaultAccelRange,
        "defaultAccelRange must match the AFS_SEL entry"
    );
    static_assert(
        gyroRanges[defaultGyroRange].fsSel == defaultGyroRange,
        "defaultGyroRange must match the FS_SEL entry"
    );

    return ImuSample{
        {s16(0) / accelLsbPerG,  s16(2) / accelLsbPerG,  s16(4) / accelLsbPerG},
        {s16(8) / gyroLsbPerDps, s16(10) / gyroLsbPerDps, s16(12) / gyroLsbPerDps}};
}




} // namespace drive::physical
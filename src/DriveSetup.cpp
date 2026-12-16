#include "DriveSetup.hpp"

#include "DriveSensors.hpp"

#include "nvs_flash.h"

#include <thread>

namespace drive {

namespace singleton {
    std::unique_ptr<sensors::DriveRpmMeter<>> Encoder = nullptr;
    std::unique_ptr<sensors::DriveAccelerometer<>> Accelerometer = nullptr;
    std::jthread AccelerometerThread;
    std::jthread EncoderThread;

}


bool SensorSetup() {
    auto bus = physical::I2CBus::create(static_cast<gpio_num_t>(tempConfig::BUS_B_SDA_PIN), static_cast<gpio_num_t>(tempConfig::BUS_B_SCL_PIN), 1);

    if(!bus) {
        Serial.printf("DRIVE: SENSOR: I2C bus failed to initialize, error: %s\n", esp_err_to_name(bus.error()));
        return false;
    }

    auto dev1 = bus->addDevice(physical::MPU6050<physical::I2CDevice>::defaultAddress, 400'000);
    if(!dev1) {
        Serial.printf("DRIVE: SENSOR: I2C device 1 failed to initialize, error: %s\n", esp_err_to_name(bus.error()));
        return false;
    }
    auto mpu = physical::MPU6050<physical::I2CDevice>::create(std::move(*dev1));

    if(!mpu) {
        Serial.printf("DRIVE: SENSOR: MPU6050 failed to initialize, error: %s\n", esp_err_to_name(bus.error()));
        return false;
    }

    auto dev2 = bus->addDevice(physical::AS5600<physical::I2CDevice>::defaultAddress, 400'000);
    if(!dev2) {
        Serial.printf("DRIVE: SENSOR: I2C device 2 failed to initialize, error: %s\n", esp_err_to_name(bus.error()));
        return false;
    }
    
    auto as = physical::AS5600<physical::I2CDevice>::create(std::move(*dev2));
    if(!as) {
        Serial.printf("DRIVE: SENSOR: AS5600 failed to initialize, error: %s\n", esp_err_to_name(bus.error()));
        return false;
    }

    nvs_flash_init();
    auto bs = drive::sensors::NvsBlobStore::create("drive");
    if (!bs) {
        Serial.printf("DRIVE: SENSOR: Failed to create NVS blob store: %s\n", esp_err_to_name(bs.error()));
        return false;
    }    
    auto accel = drive::sensors::DriveAccelerometer<>::create(std::move(*mpu), *bs, drive::sensors::CalibrationMode::Calibrate, {
        .key = "imu",
        .reference = drive::sensors::kImuLevelReference,
        .samples = 64,
        .interval = std::chrono::milliseconds(10)
    });    
    auto enc = drive::sensors::DriveRpmMeter<>::create(std::move(*as), *bs, drive::sensors::CalibrationMode::Ignore, {
        .key = "enc",
        .reference = 0,
        .samples = 64,
        .interval = std::chrono::milliseconds(10)
    });

    if(!accel || !enc) {
        Serial.printf("DRIVE: SENSOR: One of the sennsor inits failed, cba...\n");
        return false;
    }

    singleton::Accelerometer =
        std::make_unique<sensors::DriveAccelerometer<>>(std::move(*accel));

    singleton::Encoder =
        std::make_unique<sensors::DriveRpmMeter<>>(std::move(*enc));
    return true;

}

void driveSetup() {
    if(!SensorSetup()) {
        Serial.printf("DRIVE: Something in sensor setup broke...\n");
        return;
    }
    singleton::AccelerometerThread = std::jthread([](std::stop_token stop) {
        while (!stop.stop_requested()) {
            if (esp_err_t err = singleton::Accelerometer->update(); err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to update accelerometer: %d", err);
            }

            std::this_thread::sleep_for(tempConfig::ACCEL_DELAY);
        }
    });
    singleton::EncoderThread = std::jthread([](std::stop_token stop) {
        while (!stop.stop_requested()) {
            if (esp_err_t err = singleton::Encoder->update(); err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to update accelerometer: %d", err);
            }

            std::this_thread::sleep_for(tempConfig::ENCODER_DELAY);
        }
    });

    


}

} // namespace drive
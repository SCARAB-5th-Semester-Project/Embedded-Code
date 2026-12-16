#include <cstdio>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>

#include "I2CBus.hpp"
#include "MPU6050.hpp"
#include "MD20A.hpp"
#include "AS5600.hpp"
#include "config.hpp"

#include "SensorController.hpp"


#include "MotorController.hpp"
// Sketch of wiring on the DRIVE MCU. Names of your controllers/ctors are assumed.
#include <thread>

#include "DriveHandler.hpp"
#include "Comms/CommsController.hpp"
#include "Comms/Messages.hpp"
#include "Comms/UartComm.hpp"
#include "task.hpp"  // espp

#include "nvs_flash.h"

using namespace drive;
using Comms = comms::CommsController<comms::UartComm, DriveHandler, comms::Messages>;

#include <thread>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include <cstdio>

void startComms(
    ControlState& state,
    control::MotorController& motors,
    sensors::SensorController& sensors) {
    static comms::UartComm uart({
        .port = UART_NUM_1,
        .txPin = 17,
        .rxPin = 18,
        .baud = config::tasks::UartBaud
    });

    static DriveHandler handler(state, motors, sensors);

    static Comms comms(
        uart,
        handler,
        {
            .self = config::tasks::kDriveNode,
            .linkTimeout = config::tasks::LinkTimeout
        }
    );

    static std::jthread commsThread([](std::stop_token stop) {
        while (!stop.stop_requested()) {
            comms.poll();

            std::this_thread::sleep_for(
                config::tasks::CommsPollInterval
            );
        }
    });
}

static constexpr const char* TAG = "main";

extern "C" void app_main() {
    using namespace drive::physical;

    // Give USB time to re-enumerate and the monitor time to reconnect
    
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "Booted");
    printf("XD\n");
    fflush(stdout);

    auto bus = I2CBus::create(GPIO_NUM_18, GPIO_NUM_17, 0);
    if (!bus) {
        ESP_LOGE(TAG, "Failed to create I2C bus: %d", bus.error());
        return;
    }
    auto dev = bus->addDevice(MPU6050<I2CDevice>::defaultAddress, 400000);
    if (!dev) {
        ESP_LOGE(TAG, "Failed to create I2CDevice device: %d", dev.error());
        return;
    }
    auto mpu = MPU6050<I2CDevice>::create(std::move(*dev));
    if (!mpu) {
        ESP_LOGE(TAG, "Failed to create MPU6050 device: %d", mpu.error());
        return;
    }
    if (esp_err_t err = nvs_flash_init(); err != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(err));
        return;
    }
    auto bs = drive::sensors::NvsBlobStore::create("drive");
    if (!bs) {
        ESP_LOGE(TAG, "Failed to create NVS blob store: %s", esp_err_to_name(bs.error()));
        return;
    }

    ESP_LOGI(TAG, "sizeof(Sensor)=%u, stack left=%u",
         (unsigned)sizeof(drive::sensors::DriveAccelerometer<>),
         (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    auto accel = drive::sensors::DriveAccelerometer<>::create(std::move(*mpu), *bs, drive::sensors::CalibrationMode::Load, {
        .key = "imu",
        .reference = drive::sensors::kImuLevelReference,
        .samples = 64,
        .interval = std::chrono::milliseconds(10)
    });
    if(!accel) {
        ESP_LOGE(TAG, "Failed to create a sensor");
        return;
    }

    std::jthread accelThread([&accel](std::stop_token stop) {
        while (!stop.stop_requested()) {
            if (esp_err_t err = accel->update(); err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to update accelerometer: %d", err);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });
    for(;;) {
        auto latest = accel->latest();
        if(!latest) {
            ESP_LOGI(TAG, "failed to read latest");
        } else {
            printf("Accel: x: %.2f, y: %.2f, z: %.2f, \n Gyro: x: %.2f, y: %.2f, z: %.2f \n --------------\n", latest->accel_g.x, latest->accel_g.y, latest->accel_g.z, latest->gyro_dps.x, latest->gyro_dps.y, latest->gyro_dps.z);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    ESP_LOGI(TAG, "Done");
}
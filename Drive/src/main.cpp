#include <cstdio>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>

#include "I2CBus.hpp"
#include "MPU6050.hpp"


static constexpr const char* TAG = "main";

extern "C" void app_main() {
    using namespace drive::physical;
    auto bus = I2CBus::create(GPIO_NUM_16, GPIO_NUM_17);
    

    if (!bus) {
        ESP_LOGE(TAG, "Bus init failed: %s", esp_err_to_name(bus.error()));
        return;
    }

    auto dev = bus->addDevice(MPU6050<I2CDevice>::defaultAddress, 400'000);
    if (!dev) {
        ESP_LOGE(TAG, "Add device failed: %s", esp_err_to_name(dev.error()));
        return;
    }

    auto imu = MPU6050<I2CDevice>::create(std::move(*dev));
    if (!imu) {
        ESP_LOGE(TAG, "MPU6050 init failed: %s", esp_err_to_name(imu.error()));
        return;
    }

    while (true) {
        if (auto s = imu->read()) {
            ESP_LOGI(TAG, "accel[g] %.2f %.2f %.2f | gyro[dps] %.1f %.1f %.1f",
                     s->accel_g.x, s->accel_g.y, s->accel_g.z,
                     s->gyro_dps.x, s->gyro_dps.y, s->gyro_dps.z);
        } else {
            ESP_LOGW(TAG, "Read failed: %s", esp_err_to_name(s.error()));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
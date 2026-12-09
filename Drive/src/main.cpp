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


static constexpr const char* TAG = "main";

extern "C" void app_main() {
    using namespace drive::physical;

    // Give USB time to re-enumerate and the monitor time to reconnect
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "Booted");
    printf("XD\n");
    fflush(stdout);

    constexpr gpio_num_t SDA = GPIO_NUM_16;
    constexpr gpio_num_t SCL = GPIO_NUM_17;
    
    auto bus = I2CBus::create(SDA, SCL);
    if(!bus) {
        ESP_LOGE(TAG, "Bus init failed: %s", esp_err_to_name(bus.error()));
        return;
    }
    auto device = bus->addDevice(AS5600<I2CDevice, 8>::defaultAddress, 400'000);
    if(!device) {
        ESP_LOGE(TAG, "Device init failed: %s", esp_err_to_name(bus.error()));
        return;
    }    
    auto sensor = AS5600<I2CDevice, 8>::create(std::move(*device));
    if(!sensor) {
        ESP_LOGE(TAG, "Sensor init failed: %s", esp_err_to_name(bus.error()));
        return;
        
    }    
    
    for(;;) {
        auto data = sensor->readRpm(drive::config::timeouts::Clock::now());
        if(!data) {
            ESP_LOGE(TAG, "Data failed: %s", esp_err_to_name(data.error()));
            
        } else{
            printf("RPM: %f\n", *data);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    ESP_LOGI(TAG, "Done");
}
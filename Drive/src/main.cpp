#include <cstdio>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>

#include "I2CBus.hpp"
#include "MPU6050.hpp"
#include "MD20A.hpp"

static constexpr const char* TAG = "main";

extern "C" void app_main() {
    using namespace drive::physical;

    // Give USB time to re-enumerate and the monitor time to reconnect
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "Booted");
    printf("XD\n");
    fflush(stdout);

    constexpr gpio_num_t pwm = GPIO_NUM_5;
    constexpr gpio_num_t dir = GPIO_NUM_4;
    auto driver = MD20A::create(pwm, dir);

    if (!driver) {
        ESP_LOGE(TAG, "Motor driver init failed %s", esp_err_to_name(driver.error()));
        return;
    }

    for (float f = -1; f <= 1; f += 0.1f) {
        ESP_LOGI(TAG, "Speed %.1f", f);
        driver->setSpeed(f);
        vTaskDelay(pdMS_TO_TICKS(2000));
        driver->setSpeed(0);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    ESP_LOGI(TAG, "Done");
}
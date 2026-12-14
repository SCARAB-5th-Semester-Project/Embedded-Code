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

#include "Mocks/MockHandler.hpp"

#include "comms/CommsController.hpp"
#include "comms/Messages.hpp"
#include "comms/UartComm.hpp"
#include "task.hpp"  // espp

using namespace drive;
using Comms = comms::CommsController<comms::UartComm, drive::test::MockHandler, comms::Messages>;

#include <thread>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include <cstdio>

    
Comms& startComms() {
    static comms::UartComm uart({ .port = UART_NUM_1, .txPin = 17, .rxPin = 18,
                                  .baud = config::tasks::UartBaud });
    static drive::test::MockHandler handler;
    static Comms commsCtl(uart, handler,
                          { .self = config::tasks::kDriveNode,
                            .linkTimeout = config::tasks::LinkTimeout });

    esp_pthread_cfg_t cfg = esp_pthread_get_default_config();
    cfg.stack_size = 16384;
    cfg.prio = 5;
    cfg.pin_to_core = -1;
    cfg.thread_name = "comms";
    ESP_ERROR_CHECK(esp_pthread_set_cfg(&cfg));

    static std::jthread commsThread([](std::stop_token stop) {
        while (!stop.stop_requested()) {
            commsCtl.poll();
            std::this_thread::sleep_for(config::tasks::CommsPollInterval);
        }
    });
    return commsCtl;
}

static constexpr const char* TAG = "main";

extern "C" void app_main() {
    using namespace drive::physical;

    // Give USB time to re-enumerate and the monitor time to reconnect
    
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "Booted");
    printf("Comms Test\n");
    fflush(stdout);


    auto& comms = startComms();
    comms.send(config::tasks::kMainNode, comms::msg::SetSpeed{.speed = 1.23f});
    

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        comms.send(config::tasks::kMainNode, comms::msg::SensorMotor{.rpm = 1234.5f, .currentA = 1.23f, .tempC = 45.6f, .motor = 1});
    }
    ESP_LOGI(TAG, "Done");
}
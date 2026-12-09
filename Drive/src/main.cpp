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
#include "comms/CommsController.hpp"
#include "comms/Messages.hpp"
#include "comms/UartComm.hpp"
#include "task.hpp"  // espp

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


    startComms(state, motors, sensors);


    ESP_LOGI(TAG, "Done");
}
#include <cstdio>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>

#include "MPU6050.hpp"
#include "MD20A.hpp"
#include "AS5600.hpp"
#include "LM75A.hpp"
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
#include "Mocks/InMemoryRd.hpp"

#include "Calibration.hpp"
#include "nvs_flash.h"


using namespace drive;
using Comms = comms::CommsController<comms::UartComm, drive::DriveHandler, comms::Messages>;

#include <thread>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include <cstdio>

    
Comms& startComms(drive::ControlState& state, drive::control::MotorController& motors, drive::sensors::SensorController& sensors) {
    static comms::UartComm uart({ .port = UART_NUM_1, .txPin = 17, .rxPin = 18,
                                  .baud = config::tasks::UartBaud });
    static drive::DriveHandler handler(state, motors, sensors);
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
static Comms* gComms = nullptr;


extern "C" void app_main() {
    using namespace drive::physical;
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "ENTERED APP_MAIN");
    printf("ENTERED APP_MAIN\n");
    fflush(stdout);


    ESP_LOGI(TAG, "Booted");

    test::InMemoryRd rd1;
    test::InMemoryRd rd2;
    test::InMemoryRd rd3;

    auto lm = drive::physical::LM75A<test::InMemoryRd>::create(rd1);
    auto mpu = drive::physical::MPU6050<test::InMemoryRd>::create(std::move(rd2));
    auto as = drive::physical::AS5600<test::InMemoryRd>::create(std::move(rd3));

    ESP_ERROR_CHECK(nvs_flash_init());
    auto bs = drive::sensors::NvsBlobStore::create("drive");



    auto thermometer =
        drive::sensors::DriveThermometer<>::create(
            std::move(*lm),
            *bs,
            drive::sensors::CalibrationMode::Load,
            {.key = "thermometer"}
        );
    
    auto accelerometer =
        drive::sensors::DriveAccelerometer<>::create(
            std::move(*mpu),
            *bs,
            drive::sensors::CalibrationMode::Load,
            {.key = "accelerometer", .reference = drive::sensors::kImuLevelReference}
        );
    auto rpmMeter =
        drive::sensors::DriveRpmMeter<>::create(
            std::move(*as),
            *bs,
            drive::sensors::CalibrationMode::Load,
            {.key = "rpmMeter"}
        );
    
    drive::ControlState state;


    auto md = drive::physical::MD20A::create(GPIO_NUM_4, GPIO_NUM_5).value();
    
    auto motors = drive::control::MotorController::create(
        std::move(md),
        *rpmMeter,
        state,
        {}
    );
    
    sensors::SensorController sensors(
        *thermometer,
        *accelerometer,
        *rpmMeter
    );
    sensors.start(); // the motor controller cuts out without fresh encoder samples

    auto& comms = startComms(state, **motors, sensors);

    gComms = &comms;

    comms.send(config::tasks::kMainNode, comms::msg::SetSpeed{.speed = 1.23f});
    
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        comms.send(config::tasks::kMainNode, comms::msg::SetSpeed{.speed = 1.23f});
    }
    
    ESP_LOGI(TAG, "Done");
}
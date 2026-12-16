#include "SensorController.hpp"


#include <chrono>
#include <thread>
#include <utility>

#include "esp_pthread.h"
#include "esp_err.h"

#include "config.hpp"

namespace drive::sensors {

namespace {

// Thread configuration
struct ThreadConfig {
    const char* name;
    size_t priority;
    size_t stack_size;
    int core_id = -1; // Ah yes, really an int, cause ESP-IDF uses -1 for any core... cause C library
};

// Creates a C++ thread with ESP-IDF-specific settings
template<typename Function>
std::jthread create_thread(ThreadConfig config, Function&& function) {

    auto cfg = esp_pthread_get_default_config();

    cfg.thread_name = config.name;
    cfg.prio = config.priority;
    cfg.stack_size = config.stack_size;
    cfg.pin_to_core = config.core_id;
    cfg.inherit_cfg = false;

    ESP_ERROR_CHECK(esp_pthread_set_cfg(&cfg));

    return std::jthread(std::forward<Function>(function));
}

} // anonymous namepace
// didn't know  this was possibly but I guess cool cpp feature

SensorController::~SensorController() {
    stop();
}

void SensorController::start() {

    // Prevent accidental duplicate starts
    if (thermometer_thread_.joinable() ||
        accelerometer_thread_.joinable() ||
        rpm_meter_thread_.joinable()) {
        return;
    }

    // Accelerometer: highest priority
    accelerometer_thread_ = create_thread(
        {
            .name = "accelerometer",
            .priority = config::tasks::SensorControllerPriority,
            .stack_size = config::tasks::SensorControllerStackSize,
            .core_id = -1
        },
        [this](std::stop_token stop) {
            accelerometer_update_task(stop);
        }
    );

    // RPM: medium priority
    rpm_meter_thread_ = create_thread(
        {
            .name = "rpm_meter",
            .priority = config::tasks::SensorControllerPriority,
            .stack_size = config::tasks::SensorControllerStackSize,
            .core_id = -1
        },
        [this](std::stop_token stop) {
            rpm_meter_update_task(stop);
        }
    );

    // Thermometer: lowest priority
    thermometer_thread_ = create_thread(
        {
            .name = "thermometer",
            .priority = config::tasks::SensorControllerPriority,
            .stack_size = config::tasks::SensorControllerStackSize,
            .core_id = -1
        },
        [this](std::stop_token stop) {
            thermometer_update_task(stop);
        }
    );
}

void SensorController::stop() {

    // Request cancellation of all threads first
    thermometer_thread_.request_stop();
    accelerometer_thread_.request_stop();
    rpm_meter_thread_.request_stop();

    // Join all threads
    if (thermometer_thread_.joinable())
        thermometer_thread_.join();

    if (accelerometer_thread_.joinable())
        accelerometer_thread_.join();

    if (rpm_meter_thread_.joinable())
        rpm_meter_thread_.join();
}


void SensorController::thermometer_update_task(std::stop_token stop) {
    
    while(!stop.stop_requested()) {
        thermometer_.update();
        std::this_thread::sleep_for(config::tasks::ThermometerUpdateInterval);
    }
}

void SensorController::accelerometer_update_task(std::stop_token stop) {

    while(!stop.stop_requested()) {
        accelerometer_.update();
        std::this_thread::sleep_for(config::tasks::AccelerometerUpdateInterval);
    }

}

void SensorController::rpm_meter_update_task(std::stop_token stop) {
    while(!stop.stop_requested()) {
        rpm_meter_.update();
        std::this_thread::sleep_for(config::tasks::RpmMeterUpdateInterval);
    }

}




} // namespace drive::sensors
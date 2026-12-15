#pragma once

#include <cstdint>
#include <expected>
#include <memory>

#include <driver/gpio.h>
#include <esp_err.h>

#include "Portable.hpp"

namespace brain::devices {

// HC-SR04 ultrasonic distance sensor: two plain GPIOs, no bus.
//   Trig: a 10 us high pulse sends one ping.
//   Echo: goes high while the sound travels out and back. Its length -> distance.
// The echo is timed by a GPIO interrupt on both edges, so the CPU is free while waiting.
//
// Range ~2..400 cm. Leave >= 60 ms between pings of the same sensor, and don't ping the front
// and back sensors at the same moment (one can hear the other's echo).
class HcSr04 {
public:
    static std::expected<HcSr04, esp_err_t> create(gpio_num_t trig, gpio_num_t echo);

    HcSr04(const HcSr04&) = delete;
    HcSr04& operator=(const HcSr04&) = delete;
    HcSr04& operator=(HcSr04&&) = delete;
    HcSr04(HcSr04&&) noexcept = default;
    ~HcSr04();

    // Pings once and waits for the echo (up to ~30 ms, only the calling task waits).
    // ESP_ERR_TIMEOUT = no echo in time: nothing within ~4 m, or the sensor isn't connected.
    std::expected<float, esp_err_t> readCm();

private:
    // Written by the interrupt, so it lives on the heap and never moves.
    struct EchoTiming {
        gpio_num_t       echo;
        volatile int64_t riseUs  = 0;
        volatile int64_t widthUs = 0;
    };

    HcSr04(gpio_num_t trig, std::unique_ptr<EchoTiming> timing)
        : trig_(trig), timing_(std::move(timing)) {}

    static void onEchoEdge(void* arg);

    gpio_num_t trig_;
    std::unique_ptr<EchoTiming> timing_;
};

} // namespace brain::devices

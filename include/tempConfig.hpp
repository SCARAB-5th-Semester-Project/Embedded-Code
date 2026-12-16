#pragma once
#include <cstdint>
#include <chrono>


namespace tempConfig {
    using namespace std::chrono_literals;
    constexpr uint8_t BUS_A_SDA_PIN = 8;
    constexpr uint8_t BUS_A_SCL_PIN = 9;

    constexpr uint8_t BUS_B_SDA_PIN = 15;
    constexpr uint8_t BUS_B_SCL_PIN = 16;


    constexpr auto ENCODER_DELAY = 20ms;
    constexpr auto ACCEL_DELAY = 20ms;


}
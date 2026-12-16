#pragma once
#include <cstdint>
#include <chrono>


namespace tempConfig {
    using namespace std::chrono_literals;
    constexpr uint8_t BUS_A_SDA_PIN = 8;
    constexpr uint8_t BUS_A_SCL_PIN = 9;

    constexpr uint8_t BUS_B_SDA_PIN = 15;
    constexpr uint8_t BUS_B_SCL_PIN = 16;

    // Placeholder MD20A pins; replace with the board's actual wiring.
    constexpr uint8_t MOTOR_PWM_PIN = 5;
    constexpr uint8_t MOTOR_DIR_PIN = 6;
    constexpr uint8_t MOTOR_THROTTLE_CHANNEL = 2;

    constexpr auto ENCODER_DELAY = 20ms;
    constexpr auto ACCEL_DELAY = 20ms;


}
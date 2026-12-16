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

    // Smart Port signal wire of the RX8R-Pro (telemetry to the radio). A GPIO number, not a board label.
    // -1 = not wired yet, telemetry stays off.
    constexpr int SPORT_GPIO = -1;

    constexpr auto ENCODER_DELAY = 20ms;
    constexpr auto ACCEL_DELAY = 20ms;

    // The motor only follows the stick after the stick has rested in the centre for this long.
    // Needed after boot, a lost signal, a fault, or a blocked loop().
    constexpr uint32_t ARM_CENTRE_MS = 500;
    constexpr uint32_t STICK_MAX_GAP_MS = 1000;


}
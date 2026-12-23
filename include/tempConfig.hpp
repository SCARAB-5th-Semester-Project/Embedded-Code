#pragma once
#include <cstdint>
#include <chrono>


namespace tempConfig {
    using namespace std::chrono_literals;

    // false: the WiFi radio stays off completely. No OTA, no WiFi monitor, no ESP-NOW. Everything is
    // logged to the SD card instead, and flashing needs USB (env esp32-s3-devkitc-1).
    constexpr bool WIFI_ENABLED = true;

    // false: only the DATA lines, one STATUS line per second and events (connected, lost, started, ...).
    // true: everything, also wire levels, raw inputs, SD details and an I2C sweep every 30 s.
    constexpr bool DEBUG_LOG = true;

    // The clock is set from the internet when WiFi is up. This is Romania, with summer time.
    // Denmark: "CET-1CEST,M3.5.0,M10.5.0/3"
    constexpr const char* TIMEZONE = "EET-2EEST,M3.5.0/3,M10.5.0/4";

    // Pins from the "YD-ESP32-S3-DEVKIT MASTER" schematic. These are GPIO numbers, the names printed
    // inside the chip symbol, NOT the red numbers next to it (those count the module's legs).
    // The microSD pins are in MicroSDReader.cpp.

    // Two I2C buses in use, one for each of the chip's controllers. I2C_B is free, only the sweep looks there.

    // I2C_A: IMU, encoder
    constexpr uint8_t BUS_A_SDA_PIN = 6;  // leg 6
    constexpr uint8_t BUS_A_SCL_PIN = 7;  // leg 7

    constexpr uint8_t BUS_B_SDA_PIN = 41; // leg 38
    constexpr uint8_t BUS_B_SCL_PIN = 40; // leg 37

    // I2C_C: GPS, clock, OLED, expander (buttons, DIP switches, LED)
    constexpr uint8_t BUS_C_SDA_PIN = 15; // leg 8
    constexpr uint8_t BUS_C_SCL_PIN = 16; // leg 9

    // true: the OLED is a 128x64 one. false: 128x32
    constexpr bool OLED_128X64 = false;

    // Radio receiver (RX8R-Pro)
    constexpr int SBUS_GPIO = 17;         // leg 10

    // Analog inputs, only logged
    constexpr uint8_t ISENSE_PIN = 4;     // leg 4
    constexpr uint8_t VSENSE_PIN = 5;     // leg 5
    constexpr uint8_t NTC_PIN = 1;        // leg 41

    constexpr uint8_t MOTOR_PWM_PIN = 2;  // leg 40
    constexpr uint8_t MOTOR_DIR_PIN = 42; // leg 39
    // false: the stick sets the motor power directly, the encoder is not needed.
    // true: the encoder is required and the motor holds the speed (the SPEED_... values below).
    constexpr bool USE_ENCODER = false;

    // Speed handling, from SPEED_RAMP.md. Design values, not measured on the robot yet.
    constexpr float WHEEL_TURN_M = 0.732f;        // track distance per turn of the output shaft (radius 0.1165 m)
    constexpr float SPEED_MAX_MPS = 0.60f;        // at full stick
    constexpr float SPEED_UP_MPS2 = 1.0f;         // 0 to full in 0.6 s. Mud or slopes: lower, or the track slips
    constexpr float SLOW_DOWN_MPS2 = 1.5f;        // full to 0 in 0.4 s
    constexpr float MOTOR_FULL_POWER_RPM = 59.6f; // output shaft, no load, 26.6 V battery
    constexpr float MOTOR_MAX_DUTY = 0.95f;       // the MD20A needs a short pause in every pulse
    constexpr float MOTOR_DUTY_PER_S = 2.0f;      // fastest change of power while driving
    constexpr float MOTOR_FAULT_DUTY_PER_S = 6.0f; // same for faults and emergency stop: off in 0.16 s at most

    // Changing direction: slow down, stand still for this long, then go the other way. Counted from
    // the moment the motor power is 0.
    constexpr std::chrono::milliseconds REVERSE_PAUSE = 600ms;

    constexpr float mpsToRpm(float mps) { return mps * 60.0f / WHEEL_TURN_M; }

    // The same values as motor power, for driving without the encoder.
    // A stalled motor can't be noticed then: full stick against a jam is about 34 A, until you let go.
    constexpr float mpsToPower(float mps) { return mpsToRpm(mps) / MOTOR_FULL_POWER_RPM; }
    constexpr float STICK_MAX_POWER = mpsToPower(SPEED_MAX_MPS);         // 83%
    constexpr float STICK_POWER_UP_PER_S = mpsToPower(SPEED_UP_MPS2);
    constexpr float STICK_POWER_DOWN_PER_S =
        mpsToPower(SLOW_DOWN_MPS2) < MOTOR_DUTY_PER_S ? mpsToPower(SLOW_DOWN_MPS2) : MOTOR_DUTY_PER_S;
    static_assert(STICK_MAX_POWER <= MOTOR_MAX_DUTY);

    // This part of the stick travel around the centre counts as 0. Right outside it the speed starts
    // from 0, not with a jump, and full stick is still full speed.
    constexpr float STICK_DEAD_ZONE = 0.10f;

    constexpr uint8_t MOTOR_THROTTLE_CHANNEL = 2;

    // Several units (master/slave over ESP-NOW). NOT TESTED with a second unit, so off by default:
    // false keeps the single unit behaviour.
    constexpr bool UNIT_LINK_ENABLED = false;
    constexpr uint8_t MOTOR_TURN_CHANNEL = 1;
    constexpr float TURN_SIGN = -1.0f;      // stick right = turn right. Check on the robot
    constexpr uint8_t UNIT_GROUP = 1;       // same on all units of one assembly
    constexpr uint8_t UNIT_WIFI_CHANNEL = 1; // used when not joined to a WiFi network
    // Key for the messages between units, same on all units of one assembly. Placeholder:
    // change it before real use, anyone who can read this file can read and forge the messages.
    constexpr uint8_t UNIT_KEY[16] = {0x53, 0x43, 0x41, 0x52, 0x41, 0x42, 0x2D, 0x75,
                                      0x6E, 0x69, 0x74, 0x2D, 0x6B, 0x65, 0x79, 0x31};

    // Smart Port signal wire of the RX8R-Pro (telemetry to the radio). -1 turns telemetry off.
    constexpr int SPORT_GPIO = -1;        // telemetry off for the bus C test. Normally 18 (leg 11)

    constexpr auto ENCODER_DELAY = 20ms;
    constexpr auto ACCEL_DELAY = 20ms;

    // The motor only follows the stick after the stick has rested in the centre for this long.
    // Needed after boot, a lost signal, a fault, or a blocked loop().
    constexpr uint32_t ARM_CENTRE_MS = 500;
    constexpr uint32_t STICK_MAX_GAP_MS = 1000;


}
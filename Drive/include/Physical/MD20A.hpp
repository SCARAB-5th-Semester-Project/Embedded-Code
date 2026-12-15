#pragma once

#include <cstdint>
#include <expected>

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_err.h>

namespace drive::physical {

// Cytron MD20A (20A, 6V-30V brushed DC motor driver), controlled via PWM + DIR.
// Inputs accept 1.8V - 12V logic, so 3.3V GPIOs work directly.
//
// RAII: create() configures the pins and LEDC with the motor at speed 0,
// the destructor drives PWM low again. The object is move-only.
//
// Note: PWM = 0 puts the driver in sign-magnitude "brake" (motor terminals
// shorted), it does not coast.
class MD20A {
public:
    static constexpr uint32_t defaultFrequencyHz = 20000; // driver maximum

    // Configures DIR + LEDC, motor starts at speed 0.
    // Use a different LEDC channel per motor; motors running at the same
    // frequency can share a timer.
    static std::expected<MD20A, esp_err_t> create(
        gpio_num_t pwmPin,
        gpio_num_t dirPin,
        bool invertDirection = false,
        ledc_channel_t channel = LEDC_CHANNEL_0,
        ledc_timer_t timer = LEDC_TIMER_0,
        uint32_t frequencyHz = defaultFrequencyHz);

    // -1.0 (full reverse) ... 0.0 (stop) ... 1.0 (full forward), clamped.
    esp_err_t setSpeed(float speed);

    // Last commanded speed.
    float speed() const { return speed_; }

    ~MD20A();

    MD20A(const MD20A&) = delete;
    MD20A& operator=(const MD20A&) = delete;
    MD20A(MD20A&& other) noexcept;
    MD20A& operator=(MD20A&&) = delete;

private:
    static constexpr ledc_timer_bit_t resolution = LEDC_TIMER_10_BIT;
    static constexpr uint32_t maxDuty = (1u << resolution) - 1;

    MD20A(gpio_num_t dirPin, bool invert, ledc_channel_t channel)
        : dirPin_(dirPin), invert_(invert), channel_(channel) {}

    gpio_num_t dirPin_;
    bool invert_;
    ledc_channel_t channel_;
    float speed_ = 0.0f;
    bool owner_ = true; // false after being moved from
};

} // namespace drive::physical

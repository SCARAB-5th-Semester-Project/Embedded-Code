#pragma once

#include "ControlState.hpp"
#include "MD20A.hpp"
#include "MotorController.hpp" // MotorFault

#include <atomic>
#include <chrono>
#include <cstdint>
#include <expected>
#include <memory>
#include <thread>

#include <esp_err.h>

namespace drive {

// Drives the motor straight from the stick, without an encoder: stick -> ramp -> power.
// It can't know how fast the motor really turns, so it can't notice a stalled motor either.
// `maxPower` is the only thing that limits the current then.
class OpenLoopMotor {
public:
    struct Config {
        float maxPower;       // at full stick, 0..1
        float upPerS;         // how fast the power goes up, 0.1 = 10% per second
        float downPerS;
        float faultDownPerS;  // faults and emergency stop
        std::chrono::milliseconds reversePause; // standing still before going the other way
        uint32_t commandTimeoutMs; // no new command for this long: power goes down to 0
    };

    // `state` (tilt check) is not owned and must outlive the motor
    static std::expected<std::unique_ptr<OpenLoopMotor>, esp_err_t> create(
        physical::MD20A driver, ControlState& state, const Config& config);
    ~OpenLoopMotor();

    // Commands must keep coming. -1..1, a fraction of maxPower.
    void setSpeed(float normalized) noexcept;
    void stop() noexcept { setSpeed(0.0f); }
    void emergencyStop() noexcept { latchFault(control::MotorFault::EmergencyStop); }

    control::MotorFault fault() const noexcept { return fault_.load(); }
    void clearFault() noexcept;
    float duty() const noexcept { return power_.load(); }

private:
    OpenLoopMotor(physical::MD20A driver, ControlState& state, const Config& config);
    void run(std::stop_token stop);
    void latchFault(control::MotorFault fault) noexcept; // the first one wins

    const Config config_;
    ControlState& state_;
    physical::MD20A driver_; // only used by the thread
    std::atomic<float> target_{0.0f};
    std::atomic<float> power_{0.0f};
    std::atomic<uint32_t> lastCommandMs_{0};
    std::atomic<control::MotorFault> fault_{control::MotorFault::None};
    std::jthread thread_; // last: stopped before the rest goes away
};

} // namespace drive

#include "OpenLoopMotor.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <new>
#include <utility>

#include <esp_pthread.h>

namespace drive {

namespace {

using Clock = std::chrono::steady_clock;
constexpr auto PERIOD = std::chrono::milliseconds(10);

uint32_t nowMs() {
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count());
}

// Moves `value` toward `goal`, by at most `step`
float approach(float value, float goal, float step) {
    return value + std::clamp(goal - value, -step, step);
}

} // namespace

std::expected<std::unique_ptr<OpenLoopMotor>, esp_err_t> OpenLoopMotor::create(
    physical::MD20A driver, ControlState& state, const Config& config) {
    if (config.maxPower <= 0.0f || config.maxPower > 1.0f || config.upPerS <= 0.0f ||
        config.downPerS <= 0.0f || config.faultDownPerS <= 0.0f) {
        return std::unexpected(ESP_ERR_INVALID_ARG);
    }
    std::unique_ptr<OpenLoopMotor> motor(new (std::nothrow) OpenLoopMotor(std::move(driver), state, config));
    if (!motor) {
        return std::unexpected(ESP_ERR_NO_MEM);
    }

    auto thread = esp_pthread_get_default_config(); // for the next thread this task starts
    thread.thread_name = "motor";
    thread.stack_size = config::tasks::MotorControllerStackSize;
    thread.prio = config::tasks::MotorControllerPriority;
    esp_pthread_set_cfg(&thread);
    motor->thread_ = std::jthread([raw = motor.get()](std::stop_token stop) { raw->run(std::move(stop)); });
    return motor;
}

OpenLoopMotor::OpenLoopMotor(physical::MD20A driver, ControlState& state, const Config& config)
    : config_(config), state_(state), driver_(std::move(driver)) {}

OpenLoopMotor::~OpenLoopMotor() {
    thread_.request_stop();
    if (thread_.joinable()) {
        thread_.join();
    }
}

void OpenLoopMotor::setSpeed(float normalized) noexcept {
    if (std::isnan(normalized) || fault() != control::MotorFault::None) {
        return;
    }
    lastCommandMs_.store(nowMs());
    target_.store(std::clamp(normalized, -1.0f, 1.0f) * config_.maxPower);
}

void OpenLoopMotor::latchFault(control::MotorFault fault) noexcept {
    control::MotorFault none = control::MotorFault::None;
    fault_.compare_exchange_strong(none, fault);
    target_.store(0.0f);
}

void OpenLoopMotor::clearFault() noexcept {
    target_.store(0.0f);
    fault_.store(control::MotorFault::None);
}

void OpenLoopMotor::run(std::stop_token stop) {
    float power = 0.0f;
    float lastPower = 0.0f;       // the last one that was not 0: which way it went
    auto last = Clock::now();
    auto lastMoving = last;

    while (!stop.stop_requested()) {
        std::this_thread::sleep_for(PERIOD);
        const auto now = Clock::now();
        // A late round must not turn into a big jump
        const float dt = std::min(std::chrono::duration<float>(now - last).count(), 0.05f);
        last = now;
        if (power != 0.0f) {
            lastPower = power;
            lastMoving = now;
        }

        if (fault() != control::MotorFault::None || state_.getDriveStatus().health >= DriveHealth::ERROR) {
            target_.store(0.0f);
            power = approach(power, 0.0f, config_.faultDownPerS * dt);
        } else {
            // Signed: a command can arrive between reading the clock and reading its time
            const auto commandAge = static_cast<int32_t>(nowMs() - lastCommandMs_.load());
            const bool stale = commandAge > static_cast<int32_t>(config_.commandTimeoutMs);
            float target = stale ? 0.0f : target_.load();

            // The other way: down to 0 first, and stay there for a while
            if (lastPower * target < 0.0f && now - lastMoving < config_.reversePause) {
                target = 0.0f;
            }
            const bool down = std::fabs(target) < std::fabs(power);
            power = approach(power, target, (down ? config_.downPerS : config_.upPerS) * dt);
        }

        if (driver_.setSpeed(power) != ESP_OK) {
            latchFault(control::MotorFault::DriverFailure);
        }
        power_.store(power);
    }
    driver_.setSpeed(0.0f);
}

} // namespace drive

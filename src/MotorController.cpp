#include "MotorController.hpp"

#include <algorithm>
#include <cmath>
#include <new>
#include <numbers>
#include <optional>
#include <utility>

#include <esp_pthread.h>
#include <esp_log.h>

namespace drive::control {

namespace {
using SteadyClock = std::chrono::steady_clock;

constexpr float kRadToDeg = 180.0f / std::numbers::pi_v<float>;

constexpr float clampf(float v, float lo, float hi) { return std::min(std::max(v, lo), hi); }

// 32-bit milliseconds: fits a lock-free atomic. Wraps after 49 days, the subtraction in msSince() handles that.
std::uint32_t toMs(SteadyClock::time_point t) {
    return static_cast<std::uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch()).count());
}
// Signed: a command that lands just after `now` was taken gives a small negative number, not a huge one.
std::int32_t msSince(std::uint32_t then, SteadyClock::time_point now) {
    return static_cast<std::int32_t>(toMs(now) - then);
}

// Move `value` toward `goal` by at most `maxStep`.
constexpr float approach(float value, float goal, float maxStep) {
    return value + clampf(goal - value, -maxStep, maxStep);
}
} // namespace

std::expected<std::unique_ptr<MotorController>, esp_err_t> MotorController::create(
    physical::MD20A driver, const sensors::DriveRpmMeter<>& encoder,
    ControlState& state, MotorControllerConfig cfg)
{
    const bool badBasics = cfg.maxRpm <= 0.0f || cfg.period.count() <= 0 ||
                           cfg.rpmFilterAlpha <= 0.0f || cfg.rpmFilterAlpha > 1.0f ||
                           cfg.encoderMaxAge.count() <= 0 || cfg.fullPowerRpm < 0.0f ||
                           cfg.maxDuty <= 0.0f || cfg.maxDuty > 1.0f ||
                           cfg.maxDecelRpmPerS < 0.0f || cfg.faultDutySlewPerS < 0.0f;
    const bool badFusion = cfg.motion.metersPerRev <= 0.0f || cfg.gravityFadeRpm <= 0.0f ||
                           cfg.motion.pitchTauS <= 0.0f || cfg.motion.speedTauS <= 0.0f ||
                           cfg.slipMinScale < 0.0f || cfg.slipMinScale > 1.0f;
    if (badBasics || badFusion) return std::unexpected(ESP_ERR_INVALID_ARG);

    // Private constructor, so no make_unique; nothrow so OOM is an error code, not an abort.
    std::unique_ptr<MotorController> mc(
        new (std::nothrow) MotorController(std::move(driver), encoder, state, std::move(cfg)));
    if (!mc) return std::unexpected(ESP_ERR_NO_MEM);

    mc->start();
    return mc;
}

MotorController::MotorController(physical::MD20A driver, const sensors::DriveRpmMeter<>& encoder,
                                 ControlState& state, MotorControllerConfig cfg)
    : cfg_(std::move(cfg)), state_(state), encoder_(encoder),
      driver_(std::move(driver)), motion_(cfg_.motion) {}

MotorController::~MotorController() {
    thread_.request_stop();
    if (thread_.joinable()) thread_.join();
    // run() already commanded 0 on exit; driver_ destructor drives PWM low.
}

void MotorController::start() {
    // The esp_pthread config applies to the next std::thread created by this thread.
    auto pcfg = esp_pthread_get_default_config();
    pcfg.thread_name = cfg_.threadName;
    pcfg.stack_size = cfg_.stackSize;
    pcfg.prio = cfg_.priority;
    pcfg.pin_to_core = cfg_.pinToCore;
    esp_pthread_set_cfg(&pcfg);
    ESP_LOGI("MC", "before thread");
    thread_ = std::jthread([this](std::stop_token st) { run(std::move(st)); }); // FUNNY THING RAII ON THREADS DOESN"T WORK BECAUSE OF SOME ESP-IDF BULLSHIT LUCKILY THIS WON"T BE A PROBLEM UNLESS WE DECIDE TO EXPAND THE PROJECT FOR SOME MORE COMPLEX STUF XDDXXDDXXDXDXDXDD, totally not wasted 1 hour was spent here
    ESP_LOGI("MC", "after thread");
}

void MotorController::setTargetRpm(float rpm) noexcept {
    if (std::isnan(rpm)) return;
    if (fault() != MotorFault::None) return;
    lastCommandMs_.store(toMs(SteadyClock::now()), std::memory_order_relaxed);
    target_.store(clampf(rpm, -cfg_.maxRpm, cfg_.maxRpm), std::memory_order_relaxed);
}

void MotorController::latchFault(MotorFault f) noexcept {
    MotorFault expected = MotorFault::None; // first fault wins
    fault_.compare_exchange_strong(expected, f, std::memory_order_acq_rel);
    target_.store(0.0f, std::memory_order_relaxed);
}

void MotorController::clearFault() noexcept {
    target_.store(0.0f, std::memory_order_relaxed);
    fault_.store(MotorFault::None, std::memory_order_release);
}

void MotorController::run(std::stop_token st) {
    const auto period = std::chrono::duration_cast<SteadyClock::duration>(cfg_.period);
    const float encSign = cfg_.encoderInverted ? -1.0f : 1.0f;
    const float rpmToMps = cfg_.motion.metersPerRev / 60.0f;
    const float fullPowerRpm = cfg_.fullPowerRpm > 0.0f ? cfg_.fullPowerRpm : cfg_.maxRpm;
    const float accel = cfg_.maxAccelRpmPerS;
    const float decel = cfg_.maxDecelRpmPerS > 0.0f ? cfg_.maxDecelRpmPerS : accel;
    constexpr float kEaseSeconds = 0.15f;  // bigger = softer start/stop

    float ramped = 0.0f;    // linear ramp toward target [RPM]
    float eased = 0.0f;     // smoothed ramp, what we actually follow [RPM]
    float integral = 0.0f;  // [duty]
    float filtered = 0.0f;  // measured speed [RPM]
    float duty = 0.0f;
    bool primed = false;
    float lastDirection = 0.0f; // which way it went last, +1 or -1
    std::optional<SteadyClock::time_point> stallSince;
    std::optional<SteadyClock::time_point> wrongDirSince;

    const auto started = SteadyClock::now();
    auto last = started;
    auto next = last;
    auto lastMoving = last;

    while (!st.stop_requested()) {
        next += period;

        const auto now = SteadyClock::now();
        const float dt = std::chrono::duration<float>(now - last).count();
        last = now;
        if (eased != 0.0f) lastDirection = eased > 0.0f ? 1.0f : -1.0f;
        if (eased != 0.0f || duty != 0.0f) lastMoving = now;

        // --- encoder speed ---
        // Before the first sample, count from the start of this thread.
        const bool encoderLost = now - encoder_.lastUpdate().value_or(started) > cfg_.encoderMaxAge;
        if (encoderLost && (duty != 0.0f || target_.load(std::memory_order_relaxed) != 0.0f)) {
            latchFault(MotorFault::EncoderFailure);
        }
        if (const auto s = encoder_.latest(); s && !encoderLost) {
            const float raw = encSign * *s;
            filtered = primed ? filtered + cfg_.rpmFilterAlpha * (raw - filtered) : raw;
            primed = true;
        }
        measured_.store(filtered, std::memory_order_relaxed);
        groundSpeed_.store(filtered * rpmToMps, std::memory_order_relaxed);

        // --- slope check (gyro) ---
        if (primed) {
            const MotionEstimate est = motion_.update(filtered * rpmToMps, now);
            if (est.valid) {
                const float pitchDeg = est.pitchRad * kRadToDeg;
                pitchDeg_.store(pitchDeg, std::memory_order_relaxed);
                state_.gyroSlopeCheck(std::fabs(pitchDeg));
            }
        }

        const DriveStatus status = state_.getDriveStatus();
        const bool stateTrip = status.health >= DriveHealth::ERROR;
        if (stateTrip) target_.store(0.0f, std::memory_order_relaxed);

        // --- cut: no more control, power to 0 as fast as the motor driver can take ---
        if (stateTrip || encoderLost || fault() != MotorFault::None) {
            ramped = eased = integral = 0.0f;
            duty = cfg_.faultDutySlewPerS > 0.0f ? approach(duty, 0.0f, cfg_.faultDutySlewPerS * dt) : 0.0f;
            primed = false;
            stallSince.reset();
            wrongDirSince.reset();
            motion_.reset();
            driver_.setSpeed(duty);
            duty_.store(duty, std::memory_order_relaxed);
            if (SteadyClock::now() > next + period) next = SteadyClock::now();
            std::this_thread::sleep_until(next);
            continue;
        }

        // --- ease in / ease out ---
        const float limit = clampf(status.limit, 0.0f, 1.0f);
        const bool commandStale = cfg_.commandTimeout.count() > 0 &&
            msSince(lastCommandMs_.load(std::memory_order_relaxed), now) > cfg_.commandTimeout.count();
        float target = commandStale ? 0.0f : target_.load(std::memory_order_relaxed) * limit;
        // The other way: down to 0 first, and stay there for a while
        if (lastDirection * target < 0.0f && cfg_.reversePause.count() > 0 && now - lastMoving < cfg_.reversePause) {
            target = 0.0f;
        }
        // Reversing: first slow down to 0, then speed up the other way
        const bool reversing = ramped * target < 0.0f;
        const bool slowing = reversing || std::fabs(target) < std::fabs(ramped);
        ramped = approach(ramped, reversing ? 0.0f : target, (slowing ? decel : accel) * dt);
        eased += (ramped - eased) * (dt / (kEaseSeconds + dt));
        if (ramped == 0.0f && std::fabs(eased) < cfg_.standstillRpm) eased = 0.0f;

        // --- feedforward + PI ---
        float out = 0.0f; // 0 = brake
        if (target == 0.0f && eased == 0.0f) {
            // Stopped means no power at all, whatever the encoder or the integrator say
            integral = 0.0f;
        } else {
            const float error = eased - filtered;
            const float base = eased / fullPowerRpm + cfg_.kp * error;
            const float next_i = clampf(integral + cfg_.ki * error * dt,
                                        -cfg_.integralLimit, cfg_.integralLimit);
            // Don't let it build up while the motor is already at full power: it would still be
            // pushing after the stick is released
            if (std::fabs(base + next_i) <= cfg_.maxDuty || std::fabs(next_i) < std::fabs(integral)) integral = next_i;
            if (target == 0.0f) integral -= integral * (dt / (kEaseSeconds + dt)); // easing to a stop
            out = clampf(base + integral, -cfg_.maxDuty, cfg_.maxDuty);
        }

        // --- update the MD20A ---
        duty = approach(duty, out, cfg_.maxDutySlewPerS * dt);
        if (driver_.setSpeed(duty) != ESP_OK) latchFault(MotorFault::DriverFailure);
        duty_.store(duty, std::memory_order_relaxed);

        // --- stall detection ---
        if (std::fabs(duty) > cfg_.stallDuty && std::fabs(filtered) < cfg_.stallRpm) {
            if (!stallSince) stallSince = now;
            else if (now - *stallSince > cfg_.stallTimeout) latchFault(MotorFault::Stalled);
        } else {
            stallSince.reset();
        }

        // --- wrong direction ---
        // Normal braking also does this for a moment, hence the timeout.
        if (std::fabs(duty) > cfg_.wrongDirDuty && std::fabs(filtered) > cfg_.wrongDirRpm &&
            (duty > 0.0f) != (filtered > 0.0f)) {
            if (!wrongDirSince) wrongDirSince = now;
            else if (now - *wrongDirSince > cfg_.wrongDirTimeout) latchFault(MotorFault::WrongDirection);
        } else {
            wrongDirSince.reset();
        }

        if (SteadyClock::now() > next + period) next = SteadyClock::now();
        std::this_thread::sleep_until(next);
    }

    driver_.setSpeed(0.0f);
}

} // namespace drive::control
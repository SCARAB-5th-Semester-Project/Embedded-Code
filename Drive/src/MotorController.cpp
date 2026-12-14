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
                           cfg.rpmFilterAlpha <= 0.0f || cfg.rpmFilterAlpha > 1.0f;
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
    const auto stallTimeout = std::chrono::duration_cast<SteadyClock::duration>(
        config::timeouts::timeout(config::timeouts::TimeoutId::MotorStuck));
    const float encSign = cfg_.encoderInverted ? -1.0f : 1.0f;
    const float rpmToMps = cfg_.motion.metersPerRev / 60.0f;

    // Controller state (reset whenever the motor is cut)
    float ramped = 0.0f;     // eased target [RPM]
    float integral = 0.0f;   // [duty]
    float filtered = 0.0f;   // filtered measurement [RPM]
    float duty = 0.0f;
    float traction = 1.0f;   // 1 = full target, lower while slipping
    bool primed = false;
    std::optional<SteadyClock::time_point> stallSince;

    MotionEstimate est{};

    auto last = SteadyClock::now();
    auto next = last;

    while (!st.stop_requested()) {
        next += period;

        const auto now = SteadyClock::now();
        const float dt = std::chrono::duration<float>(now - last).count();
        last = now;

        // --- read speed (the sensor task updates the encoder, we only look) ---
        if (const auto s = encoder_.latest()) {
            const float raw = encSign * *s;
            filtered = primed ? filtered + cfg_.rpmFilterAlpha * (raw - filtered) : raw;
            primed = true;
            measured_.store(filtered, std::memory_order_relaxed);
        }

        // --- sensor fusion: pitch, ground speed, slip ---
        est = primed ? motion_.update(filtered * rpmToMps, now) : MotionEstimate{};
        pitchDeg_.store(est.pitchRad * kRadToDeg, std::memory_order_relaxed);
        groundSpeed_.store(est.valid ? est.speedMps : filtered * rpmToMps, std::memory_order_relaxed);
        slipping_.store(est.slipping, std::memory_order_relaxed);

        // --- ControlState: report slope, obey health/limit ---
        if (est.valid) state_.gyroSlopeCheck(std::fabs(est.pitchRad) * kRadToDeg);

        const DriveStatus status = state_.getDriveStatus();
        const bool stateTrip = status.health >= DriveHealth::ERROR;
        if (stateTrip) {
            // Drop the user's intent too, so the motor doesn't lurch back
            // into motion when the state recovers by itself.
            target_.store(0.0f, std::memory_order_relaxed);
        }

        // --- cut: brake immediately, bypassing ramp and slew ---
        if (stateTrip || fault() != MotorFault::None) {
            ramped = integral = duty = 0.0f;
            traction = 1.0f;
            primed = false;
            stallSince.reset();
            motion_.reset();
            driver_.setSpeed(0.0f);
            duty_.store(0.0f, std::memory_order_relaxed);
            traction_.store(1.0f, std::memory_order_relaxed);
            std::this_thread::sleep_until(next);
            continue;
        }

        // --- traction control: back off while slipping ---
        traction = est.slipping
                       ? std::max(cfg_.slipMinScale, traction - cfg_.slipBackoffPerS * dt)
                       : std::min(1.0f, traction + cfg_.slipRecoverPerS * dt);
        traction_.store(traction, std::memory_order_relaxed);

        // --- throttle (status.limit) * traction, then ease the target ---
        const float limit = clampf(status.limit, 0.0f, 1.0f);
        const float target = target_.load(std::memory_order_relaxed) * limit * traction;
        ramped = approach(ramped, target, cfg_.maxAccelRpmPerS * dt);

        // --- feedforward + gravity + PI ---
        const float error = ramped - filtered;

        if (ramped == 0.0f && std::fabs(filtered) < cfg_.stallRpm) {
            integral = 0.0f; // at rest, don't wind up
        } else {
            integral = clampf(integral + cfg_.ki * error * dt,
                              -cfg_.integralLimit, cfg_.integralLimit);
        }

        // Gravity always pulls back downhill, so the compensation is along
        // +forward whichever way we travel (pitch > 0 = nose up).
        float gravityFf = 0.0f;
        if (est.valid) {
            const float fade = clampf(std::fabs(ramped) / cfg_.gravityFadeRpm, 0.0f, 1.0f);
            gravityFf = cfg_.gravityDutyPerSin * std::sin(est.pitchRad) * fade;
        }

        const float out = clampf(ramped / cfg_.maxRpm + gravityFf + cfg_.kp * error + integral,
                                 -1.0f, 1.0f);

        // --- slew-limit the actual driver command ---
        duty = approach(duty, out, cfg_.maxDutySlewPerS * dt);
        if (driver_.setSpeed(duty) != ESP_OK) latchFault(MotorFault::DriverFailure);
        duty_.store(duty, std::memory_order_relaxed);

        // --- stall detection: high duty but no rotation ---
        if (std::fabs(duty) > cfg_.stallDuty && std::fabs(filtered) < cfg_.stallRpm) {
            if (!stallSince) stallSince = now;
            else if (now - *stallSince > stallTimeout) latchFault(MotorFault::Stalled);
        } else {
            stallSince.reset();
        }

        // --- keep the period; resync if we overran badly ---
        if (SteadyClock::now() > next + period) next = SteadyClock::now();
        std::this_thread::sleep_until(next);
    }

    driver_.setSpeed(0.0f);
}

} // namespace drive::control
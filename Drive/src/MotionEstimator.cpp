#include "MotionEstimator.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace drive::control {

namespace {
constexpr float kDegToRad = std::numbers::pi_v<float> / 180.0f;
// While slipping only this fraction of the normal encoder pull is applied,
// just enough to stop accelerometer drift from growing without bound.
constexpr float kSlipTrustScale = 0.1f;
} // namespace

void MotionEstimator::reset() {
    est_ = MotionEstimate{};
    initialized_ = false;
    slipping_ = false;
    slipSince_.reset();
    pitch_ = speed_ = 0.0f;
}

const MotionEstimate& MotionEstimator::update(float encoderMps, Clock::time_point now) {
    std::optional<ImuMotion> imu;
    {
        std::lock_guard lock(mutex_);
        imu = latest_;
    }

    // No IMU or a stale one: encoder-only, re-seed when it comes back.
    if (!imu || now - imu->stamp > cfg_.maxSampleAge) {
        reset();
        est_.speedMps = encoderMps;
        return est_;
    }

    const bool isNew = !initialized_ || imu->stamp != lastStamp_;
    float dt = 0.0f;
    if (initialized_) {
        dt = std::chrono::duration<float>(imu->stamp - lastStamp_).count();
        if (dt < 0.0f || dt > 2.0f * std::chrono::duration<float>(cfg_.maxSampleAge).count()) {
            initialized_ = false; // timestamp glitch or long gap: re-seed
        }
    }

    const float pitchAcc = std::atan2(imu->forwardG, imu->verticalG);

    if (!initialized_) {
        pitch_ = pitchAcc;
        speed_ = encoderMps;
        slipping_ = false;
        slipSince_.reset();
        lastStamp_ = imu->stamp;
        initialized_ = true;
    } else if (isNew && dt > 0.0f) {
        // Pitch: gyro, corrected by gravity while the force is close to 1 g.
        const float mag = std::hypot(imu->forwardG, imu->verticalG);
        const float k = (std::fabs(mag - 1.0f) < cfg_.accelTrustBandG)
                            ? dt / (cfg_.pitchTauS + dt) : 0.0f;
        pitch_ = (1.0f - k) * (pitch_ + imu->pitchRateDps * kDegToRad * dt) + k * pitchAcc;

        // Forward specific force = a + g*sin(pitch)  ->  a = (f - sin(pitch)) * g
        const float accel = (imu->forwardG - std::sin(pitch_)) * cfg_.gravity;

        // Speed: integrate, then pull toward the wheel (barely, while slipping).
        speed_ += accel * dt;
        float gain = dt / (cfg_.speedTauS + dt);
        if (slipping_) gain *= kSlipTrustScale;
        speed_ += gain * (encoderMps - speed_);

        lastStamp_ = imu->stamp;
    }

    // Slip detection runs every cycle so the debounce uses real time.
    const float diff = encoderMps - speed_;
    const float denom = std::max({std::fabs(encoderMps), std::fabs(speed_), cfg_.slipMinSpeedMps});
    const float ratio = diff / denom;

    const float limit = slipping_ ? 0.5f * cfg_.slipRatioLimit : cfg_.slipRatioLimit; // hysteresis
    const bool beyond = std::fabs(ratio) > limit && std::fabs(diff) > cfg_.slipMinDiffMps;

    if (beyond) {
        if (!slipSince_) slipSince_ = now;
        if (now - *slipSince_ >= cfg_.slipDebounce) slipping_ = true;
    } else {
        slipSince_.reset();
        slipping_ = false;
    }

    est_.valid = true;
    est_.pitchRad = pitch_;
    est_.speedMps = speed_;
    est_.slipRatio = ratio;
    est_.slipping = slipping_;
    return est_;
}

} // namespace drive::control
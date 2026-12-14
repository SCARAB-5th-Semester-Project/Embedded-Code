#pragma once

#include <chrono>
#include <mutex>
#include <optional>

#include "config.hpp"

namespace drive::control {

// One calibrated IMU sample in the chassis frame (take it from Accelerometer::latest()).
// The code that builds it is responsible for axis mapping and signs.
struct ImuMotion {
    float forwardG = 0.0f;      // specific force along travel direction [g], + = forward, gravity included
    float verticalG = 1.0f;     // specific force along chassis "up" axis [g], ~ +1 when level
    float pitchRateDps = 0.0f;  // [deg/s], + = nose up
    std::chrono::steady_clock::time_point stamp{}; // when the sample was taken
};

struct MotionEstimatorConfig {
    // Encoder RPM -> ground speed: wheel circumference * (wheel rev / encoder rev).
    float metersPerRev = config::motion::METERS_PER_REV;
    float gravity = config::motion::GRAVITY_MPS2;

    float pitchTauS = config::motion::PITCH_FILTER_TAU_S;       // gyro/accel crossover
    float speedTauS = config::motion::SPEED_FILTER_TAU_S;       // how fast IMU speed is pulled to the encoder
    float accelTrustBandG = config::motion::ACCEL_TRUST_BAND_G; // ignore accel pitch when |f| is this far from 1 g

    float slipRatioLimit = config::motion::SLIP_RATIO_LIMIT;
    float slipMinDiffMps = config::motion::SLIP_MIN_DIFF_MPS;
    float slipMinSpeedMps = config::motion::SLIP_MIN_SPEED_MPS; // denominator floor for the ratio
    std::chrono::milliseconds slipDebounce = config::motion::SLIP_DEBOUNCE;

    std::chrono::milliseconds maxSampleAge = config::motion::IMU_MAX_AGE; // older than this = IMU lost
};

struct MotionEstimate {
    bool valid = false;           // IMU fresh and filters running
    float pitchRad = 0.0f;        // + = nose up
    float speedMps = 0.0f;        // fused speed (encoder speed when !valid)
    float slipRatio = 0.0f;       // (wheel - fused) / max(|wheel|, |fused|, floor)
    bool slipping = false;
};

// Fuses the IMU with the wheel encoder:
//  - pitch: complementary filter (gyro rate, corrected by the gravity vector)
//  - speed: integrated forward acceleration (gravity removed), slowly pulled
//           toward the encoder; the pull is mostly off while slipping
//  - slip:  wheel speed vs fused speed, debounced, with hysteresis
// No ESP-IDF dependencies (host-testable).
// Threading: publishImu() may be called from any thread (e.g. the sensor task);
// update()/reset() belong to the single control thread.
class MotionEstimator {
public:
    using Clock = std::chrono::steady_clock;

    explicit MotionEstimator(MotionEstimatorConfig cfg = {}) : cfg_(cfg) {}

    // Thread-safe: hand over the newest IMU sample.
    void publishImu(const ImuMotion& m) {
        std::lock_guard lock(mutex_);
        latest_ = m;
    }

    void reset();

    // encoderMps: signed wheel speed, + = forward. Call every control cycle.
    // Without a fresh IMU sample the result is encoder-only (valid == false).
    const MotionEstimate& update(float encoderMps, Clock::time_point now);

private:
    MotionEstimatorConfig cfg_;
    MotionEstimate est_;

    mutable std::mutex mutex_;
    std::optional<ImuMotion> latest_; // guarded by mutex_

    bool initialized_ = false;
    Clock::time_point lastStamp_{};
    float pitch_ = 0.0f;
    float speed_ = 0.0f;
    bool slipping_ = false;
    std::optional<Clock::time_point> slipSince_;
};

} // namespace drive::control
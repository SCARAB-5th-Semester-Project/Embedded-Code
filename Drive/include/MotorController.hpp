#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <memory>
#include <thread>

#include <esp_err.h>

#include "config.hpp"
#include "ControlState.hpp"
#include "DriveSensors.hpp"   // DriveRpmMeter
#include "MD20A.hpp"
#include "MotionEstimator.hpp"

namespace drive::control {

// Local faults that have no bit in DriveFault.
enum class MotorFault : std::uint8_t {
    None,
    Stalled,         // high duty but no rotation for stallTimeout
    EncoderFailure,  // no fresh encoder sample while driving, or reportEncoderFailure()
    DriverFailure,   // MD20A::setSpeed failed
    EmergencyStop,   // requested via emergencyStop()
    WrongDirection,  // wheel keeps turning against the duty: motor wires or encoder direction swapped
};

struct MotorControllerConfig {
    float maxRpm = config::motor::MAX_RPM; // speed at full stick

    // Speed the motor would reach at full power without load, for the feedforward. 0 = same as maxRpm.
    float fullPowerRpm = 0.0f;
    float maxDuty = 1.0f; // never more power than this, 0..1

    float kp = config::motor::KP;
    float ki = config::motor::KI;
    float integralLimit = config::motor::INTEGRAL_LIMIT;

    float maxAccelRpmPerS = config::motor::MAX_ACCEL_RPM_PER_S;
    float maxDecelRpmPerS = 0.0f; // slowing down. 0 = same as maxAccelRpmPerS
    // Changing direction: stand still for this long first, counted from no power. 0 = don't wait.
    std::chrono::milliseconds reversePause{0};
    float maxDutySlewPerS = config::motor::MAX_DUTY_SLEW_PER_S;
    // Faults and emergency stop: how fast the power goes to 0. An instant 0 shorts the spinning motor,
    // which gives a big current spike. 0 = instant.
    float faultDutySlewPerS = 0.0f;
    float rpmFilterAlpha = config::motor::RPM_FILTER_ALPHA;

    bool encoderInverted = false; // encoder counts opposite to motor "forward"

    float stallDuty = config::motor::STALL_DUTY;
    float stallRpm = config::motor::STALL_RPM;
    std::chrono::milliseconds stallTimeout = config::motor::STALL_TIMEOUT;

    float standstillRpm = config::limits::MOTOR_SPEED_STUCK_RPM; // below this it counts as standing still

    // Setpoints must keep coming (setTargetRpm / setSpeed / stop). If they stop for this long, e.g.
    // because the caller is blocked, the motor eases to a stop and resumes with the next one. 0 = off.
    std::chrono::milliseconds commandTimeout = config::motor::COMMAND_TIMEOUT;

    // Driving on an old speed reading makes the loop push the motor the wrong way, so it cuts instead.
    std::chrono::milliseconds encoderMaxAge = config::motor::ENCODER_MAX_AGE;

    float wrongDirDuty = config::motor::WRONG_DIR_DUTY;
    float wrongDirRpm = config::motor::WRONG_DIR_RPM;
    std::chrono::milliseconds wrongDirTimeout = config::motor::WRONG_DIR_TIMEOUT;

    std::chrono::milliseconds period = config::tasks::MotorControlInterval;

    // --- sensor fusion (IMU + encoder) ---
    // Feed samples with publishImu(); until one arrives (or if they go stale)
    // the controller runs on the encoder alone.
    MotionEstimatorConfig motion{};

    // NOT USED by run() yet. Slope compensation: extra duty at sin(pitch) = 1, faded in with |target|
    // so a stopped robot is not pushed uphill.
    float gravityDutyPerSin = config::motion::GRAVITY_DUTY_PER_SIN;
    float gravityFadeRpm = config::motion::GRAVITY_FADE_RPM;

    // NOT USED by run() yet. Traction control: while slipping, the target is scaled down at
    // slipBackoffPerS (fraction/s) to slipMinScale, then recovers at slipRecoverPerS.
    float slipBackoffPerS = config::motion::SLIP_BACKOFF_PER_S;
    float slipRecoverPerS = config::motion::SLIP_RECOVER_PER_S;
    float slipMinScale = config::motion::SLIP_MIN_SCALE;

    // ESP-IDF pthread settings for the control thread
    const char* threadName = "motor";
    std::size_t stackSize = config::tasks::MotorControllerStackSize;
    std::size_t priority = config::tasks::MotorControllerPriority;
    int pinToCore = -1; // -1 = no affinity
};

// Closed-loop speed controller for one track: MD20A + AS5600 (+ IMU).
// It only READS the encoder; the sensor task is the one that updates it.
// A dedicated thread runs the loop; all public methods are thread-safe.
//
// Pipeline: target RPM * ControlState limit -> accel ramp -> easing
// -> feedforward + PI -> duty slew limiter -> MD20A.
// ControlState health >= ERROR, any MotorFault or a lost encoder cuts the motor.
class MotorController {
public:
    // `encoder` and `state` are not owned and must outlive the controller.
    static std::expected<std::unique_ptr<MotorController>, esp_err_t> create(
        physical::MD20A driver,
        const sensors::DriveRpmMeter<>& encoder,
        ControlState& state,
        MotorControllerConfig cfg = {});

    ~MotorController(); // stops and joins the thread, driver goes low



    MotorController(const MotorController&) = delete;
    MotorController& operator=(const MotorController&) = delete;
    MotorController(MotorController&&) = delete;
    MotorController& operator=(MotorController&&) = delete;

    // Target in RPM, signed, clamped to +-maxRpm. Ignored while faulted.
    void setTargetRpm(float rpm) noexcept;
    // Target as fraction of maxRpm, -1.0 ... 1.0.
    void setSpeed(float normalized) noexcept { setTargetRpm(normalized * cfg_.maxRpm); }
    void stop() noexcept { setTargetRpm(0.0f); } // eased stop

    // Hand the newest IMU sample to the controller. Thread-safe, call from the sensor task.
    void publishImu(const ImuMotion& m) { motion_.publishImu(m); }

    // Fast brake (see faultDutySlewPerS) + latched fault.
    void emergencyStop() noexcept { latchFault(MotorFault::EmergencyStop); }
    // For the sensor task: call when the encoder keeps failing to update.
    void reportEncoderFailure() noexcept { latchFault(MotorFault::EncoderFailure); }

    [[nodiscard]] MotorFault fault() const noexcept { return fault_.load(std::memory_order_acquire); }
    // Clears the local fault; the motor stays at target 0 until a new target is set.
    void clearFault() noexcept;

    [[nodiscard]] float targetRpm() const noexcept { return target_.load(std::memory_order_relaxed); }
    [[nodiscard]] float measuredRpm() const noexcept { return measured_.load(std::memory_order_relaxed); }
    [[nodiscard]] float duty() const noexcept { return duty_.load(std::memory_order_relaxed); }

    // Fusion outputs (encoder-only speed / 0 / false while there is no fresh IMU data)
    [[nodiscard]] float groundSpeedMps() const noexcept { return groundSpeed_.load(std::memory_order_relaxed); }
    [[nodiscard]] float pitchDeg() const noexcept { return pitchDeg_.load(std::memory_order_relaxed); }
    [[nodiscard]] bool slipping() const noexcept { return slipping_.load(std::memory_order_relaxed); }
    [[nodiscard]] float tractionScale() const noexcept { return traction_.load(std::memory_order_relaxed); }

    [[nodiscard]] const MotorControllerConfig& settings() const noexcept { return cfg_; }

private:
    MotorController(physical::MD20A driver, const sensors::DriveRpmMeter<>& encoder,
                    ControlState& state, MotorControllerConfig cfg);

    void start();
    void run(std::stop_token st);
    void latchFault(MotorFault f) noexcept; // first fault wins, zeroes the target

    MotorControllerConfig cfg_;
    ControlState& state_;
    const sensors::DriveRpmMeter<>& encoder_; // read-only view, updated by the sensor task

    // Shared with other threads
    std::atomic<float> target_{0.0f};
    std::atomic<std::uint32_t> lastCommandMs_{0}; // when the last setpoint came in (steady clock)
    std::atomic<float> measured_{0.0f};
    std::atomic<float> duty_{0.0f};
    std::atomic<float> groundSpeed_{0.0f};
    std::atomic<float> pitchDeg_{0.0f};
    std::atomic<float> traction_{1.0f};
    std::atomic<bool> slipping_{false};
    std::atomic<MotorFault> fault_{MotorFault::None};

    // Touched only by the control thread while it runs
    physical::MD20A driver_;
    MotionEstimator motion_; // control thread owns update()/reset(); publishImu() is thread-safe

    // Must be last: destroyed (stopped + joined) before anything above
    std::jthread thread_;
};

} // namespace drive::control
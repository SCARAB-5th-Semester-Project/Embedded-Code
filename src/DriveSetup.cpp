#include "DriveSetup.hpp"

#include "DriveSensors.hpp"
#include "Monitor.h"
#include "OpenLoopMotor.h"
#include "SharedI2C.h"

#include "nvs_flash.h"

#include <atomic>
#include <expected>
#include <cmath>
#include <memory>
#include <optional>
#include <thread>
#include <type_traits>
#include <utility>

namespace drive {

using MotorType = std::conditional_t<tempConfig::USE_ENCODER, control::MotorController, OpenLoopMotor>;

namespace singleton {
    std::unique_ptr<sensors::DriveRpmMeter<>> Encoder = nullptr;
    std::unique_ptr<sensors::DriveAccelerometer<>> Accelerometer = nullptr;
    ControlState State;
    std::unique_ptr<MotorType> Motor = nullptr;
    std::jthread AccelerometerThread;
    std::jthread EncoderThread;
    std::atomic<bool> ImuReady{false};
    std::atomic<bool> EncoderReady{false};
    std::atomic<bool> Ready{false}; // the motor control is running
}

namespace {
// Only touched by the task that calls driveFromStick() / disarm()
bool armed = false;
uint32_t stickMovedMs = 0;
uint32_t lastStickMs = 0;

// Angle between the chassis and level, from where gravity points. Uses the average of the buffered
// samples (64 x 20 ms), so bumps and acceleration mostly cancel out.
std::optional<float> tiltDeg() {
    const auto avg = singleton::Accelerometer->average();
    if (!avg) return std::nullopt;
    const Vector3& a = avg->accel_g;
    return std::atan2(std::hypot(a.x, a.y), a.z) * 57.2957795f;
}

void checkTilt() {
    if (const auto tilt = tiltDeg()) singleton::State.gyroSlopeCheck(*tilt);
}

// The sensors keep their last value after they stop answering, so check how old it is.
template <typename Sensor>
bool isFresh(const Sensor& sensor) {
    const auto updated = sensor.lastUpdate();
    return updated && config::timeouts::Clock::now() - *updated <= config::motor::ENCODER_MAX_AGE;
}

using Imu = physical::MPU6050<physical::I2CDevice>;
using EncoderChip = physical::AS5600<physical::I2CDevice>;

// Normal speed first. If nothing answers, slower: long wires or weak pull-ups can need that.
constexpr uint32_t I2C_SPEEDS[] = {400'000, 100'000};

std::expected<sensors::NvsBlobStore, esp_err_t> openStore() {
    if (esp_err_t err = nvs_flash_init(); err != ESP_OK) {
        return std::unexpected(err);
    }
    return sensors::NvsBlobStore::create("drive");
}

// `out`: where problems are reported
bool startImu(physical::I2CBus& bus, Print& out) {
    constexpr uint8_t WHO_AM_I = 0x75;
    if (singleton::ImuReady.load(std::memory_order_acquire)) {
        return true;
    }

    for (const uint32_t speed : I2C_SPEEDS) {
        for (const uint8_t address : {0x68, 0x69}) { // 0x69 when its AD0 pin is high
            auto device = bus.addDevice(address, speed);
            uint8_t id = 0;
            if (!device || device->readRegisters(WHO_AM_I, {&id, 1}) != ESP_OK) {
                continue;
            }
            auto mpu = Imu::create(std::move(*device));
            if (!mpu) {
                out.printf("IMU: 0x%02X on bus A answers, but is not a chip we know (id 0x%02X): %s\n",
                           static_cast<unsigned int>(address), static_cast<unsigned int>(id),
                           esp_err_to_name(mpu.error()));
                return false;
            }
            auto store = openStore();
            if (!store) {
                out.printf("IMU: storage failed: %s\n", esp_err_to_name(store.error()));
                return false;
            }
            auto accel = sensors::DriveAccelerometer<>::create(std::move(*mpu), *store, sensors::CalibrationMode::Calibrate, {
                .key = "imu",
                .reference = sensors::kImuLevelReference,
                .samples = 64,
                .interval = std::chrono::milliseconds(10)
            });
            if (!accel) {
                out.printf("IMU: calibration failed: %s\n", esp_err_to_name(accel.error()));
                return false;
            }
            singleton::Accelerometer = std::make_unique<sensors::DriveAccelerometer<>>(std::move(*accel));
            singleton::AccelerometerThread = std::jthread([](std::stop_token stop) {
                while (!stop.stop_requested()) {
                    if (singleton::Accelerometer->update() == ESP_OK) {
                        checkTilt();
                    }
                    std::this_thread::sleep_for(tempConfig::ACCEL_DELAY);
                }
            });
            singleton::ImuReady.store(true, std::memory_order_release);
            Monitor.printf("IMU: running, 0x%02X on bus A at %lu kHz (id 0x%02X), calibrated\n",
                           static_cast<unsigned int>(address), static_cast<unsigned long>(speed / 1000),
                           static_cast<unsigned int>(id));
            return true;
        }
    }
    out.println("IMU: nothing at 0x68 or 0x69 on bus A");
    return false;
}

bool startEncoder(physical::I2CBus& bus, Print& out) {
    constexpr uint8_t STATUS = 0x0B;
    if (singleton::EncoderReady.load(std::memory_order_acquire)) {
        return true;
    }

    for (const uint32_t speed : I2C_SPEEDS) {
        auto device = bus.addDevice(EncoderChip::defaultAddress, speed);
        uint8_t status = 0;
        if (!device || device->readRegisters(STATUS, {&status, 1}) != ESP_OK) {
            continue;
        }
        auto chip = EncoderChip::create(std::move(*device));
        if (!chip) {
            const char* why = (status & 0x08) ? "too close" : (status & 0x10) ? "too far away" : "missing";
            out.printf("ENCODER: 0x36 on bus A answers, but the magnet is %s (status 0x%02X)\n",
                       why, static_cast<unsigned int>(status));
            return false;
        }
        auto store = openStore();
        if (!store) {
            out.printf("ENCODER: storage failed: %s\n", esp_err_to_name(store.error()));
            return false;
        }
        auto meter = sensors::DriveRpmMeter<>::create(std::move(*chip), *store, sensors::CalibrationMode::Ignore, {
            .key = "enc",
            .reference = 0,
            .samples = 64,
            .interval = std::chrono::milliseconds(10)
        });
        if (!meter) {
            out.printf("ENCODER: setup failed: %s\n", esp_err_to_name(meter.error()));
            return false;
        }
        singleton::Encoder = std::make_unique<sensors::DriveRpmMeter<>>(std::move(*meter));
        singleton::EncoderThread = std::jthread([](std::stop_token stop) {
            while (!stop.stop_requested()) {
                singleton::Encoder->update(); // a dead encoder shows up as an old sample
                std::this_thread::sleep_for(tempConfig::ENCODER_DELAY);
            }
        });
        singleton::EncoderReady.store(true, std::memory_order_release);
        Monitor.printf("ENCODER: running, 0x36 on bus A at %lu kHz\n", static_cast<unsigned long>(speed / 1000));
        return true;
    }
    out.println("ENCODER: nothing at 0x36 on bus A");
    return false;
}
// The encoder must have started for the first one
template <typename Motor>
std::expected<std::unique_ptr<Motor>, esp_err_t> createMotor(physical::MD20A driver) {
    if constexpr (std::is_same_v<Motor, control::MotorController>) {
        control::MotorControllerConfig speed;
        speed.maxRpm = tempConfig::mpsToRpm(tempConfig::SPEED_MAX_MPS);
        speed.fullPowerRpm = tempConfig::MOTOR_FULL_POWER_RPM;
        speed.maxDuty = tempConfig::MOTOR_MAX_DUTY;
        speed.maxAccelRpmPerS = tempConfig::mpsToRpm(tempConfig::SPEED_UP_MPS2);
        speed.maxDecelRpmPerS = tempConfig::mpsToRpm(tempConfig::SLOW_DOWN_MPS2);
        speed.maxDutySlewPerS = tempConfig::MOTOR_DUTY_PER_S;
        speed.faultDutySlewPerS = tempConfig::MOTOR_FAULT_DUTY_PER_S;
        speed.reversePause = tempConfig::REVERSE_PAUSE;
        speed.motion.metersPerRev = tempConfig::WHEEL_TURN_M;
        return Motor::create(std::move(driver), *singleton::Encoder, singleton::State, speed);
    } else {
        return Motor::create(std::move(driver), singleton::State, {
            .maxPower = tempConfig::STICK_MAX_POWER,
            .upPerS = tempConfig::STICK_POWER_UP_PER_S,
            .downPerS = tempConfig::STICK_POWER_DOWN_PER_S,
            .faultDownPerS = tempConfig::MOTOR_FAULT_DUTY_PER_S,
            .reversePause = tempConfig::REVERSE_PAUSE,
            .commandTimeoutMs = static_cast<uint32_t>(config::motor::COMMAND_TIMEOUT.count()),
        });
    }
}
} // namespace

void driveSetup(Print& out) {
    if (singleton::Ready.load(std::memory_order_acquire)) {
        return;
    }

    physical::I2CBus* bus = SharedI2C::busA();
    if (bus == nullptr) {
        out.println("DRIVE: I2C bus A did not start");
        return;
    }
    const bool imu = startImu(*bus, out);
    const bool encoder = startEncoder(*bus, out);
    if (!imu || (tempConfig::USE_ENCODER && !encoder)) {
        return; // the readings of the one that works are available
    }

    auto driver = physical::MD20A::create(
        static_cast<gpio_num_t>(tempConfig::MOTOR_PWM_PIN),
        static_cast<gpio_num_t>(tempConfig::MOTOR_DIR_PIN));
    if (!driver) {
        out.printf("DRIVE: Motor driver failed to initialize, error: %s\n",
                      esp_err_to_name(driver.error()));
        return;
    }

    auto motor = createMotor<MotorType>(std::move(*driver));
    if (!motor) {
        out.printf("DRIVE: Motor controller failed to initialize, error: %s\n",
                      esp_err_to_name(motor.error()));
        return;
    }
    singleton::Motor = std::move(*motor);

    singleton::Ready.store(true, std::memory_order_release);
}

bool driveReady() noexcept {
    return singleton::Ready.load(std::memory_order_acquire);
}

void setMotorSpeed(float normalized) noexcept {
    if (driveReady()) {
        singleton::Motor->setSpeed(normalized);
    }
}

void stopMotor() noexcept {
    if (driveReady()) {
        singleton::Motor->stop();
    }
}

void disarm() noexcept {
    armed = false;
    stickMovedMs = millis();
    stopMotor();
}

void cutMotor() noexcept {
    if (driveReady()) {
        singleton::Motor->emergencyStop();
    }
    disarm();
}

void driveFromStick(float normalized) noexcept {
    if (!driveReady()) {
        return;
    }

    const uint32_t now = millis();
    const bool gap = now - lastStickMs > tempConfig::STICK_MAX_GAP_MS;
    lastStickMs = now;

    const bool unhealthy = singleton::State.getDriveStatus().health >= DriveHealth::ERROR;
    const bool faulted = singleton::Motor->fault() != control::MotorFault::None;
    if (armed && (gap || unhealthy || faulted)) {
        disarm();
    }

    if (!armed) {
        singleton::Motor->stop();
        if (normalized != 0.0f || gap) { // axis() has a deadband, so a centred stick is exactly 0
            stickMovedMs = now;
        }
        if (unhealthy || now - stickMovedMs < tempConfig::ARM_CENTRE_MS) {
            return;
        }
        singleton::Motor->clearFault();
        armed = true;
    }
    singleton::Motor->setSpeed(normalized);
}

DriveState driveState() noexcept {
    if (!driveReady()) return DriveState::NotReady;
    if (singleton::State.getDriveStatus().health >= DriveHealth::ERROR) return DriveState::TooSteep;
    switch (singleton::Motor->fault()) {
        case control::MotorFault::None:           break;
        case control::MotorFault::Stalled:        return DriveState::Stalled;
        case control::MotorFault::EncoderFailure: return DriveState::EncoderLost;
        case control::MotorFault::DriverFailure:  return DriveState::MotorDriver;
        case control::MotorFault::EmergencyStop:  return DriveState::EmergencyStop;
        case control::MotorFault::WrongDirection: return DriveState::WrongDirection;
    }
    return armed ? DriveState::Armed : DriveState::CentreStick;
}

const char* driveStatusText() noexcept {
    switch (driveState()) {
        case DriveState::NotReady:       return "not ready";
        case DriveState::CentreStick:    return "centre the stick";
        case DriveState::Armed:          return "armed";
        case DriveState::TooSteep:       return "cut: too steep";
        case DriveState::Stalled:        return "fault: stalled";
        case DriveState::EncoderLost:    return "fault: encoder lost";
        case DriveState::MotorDriver:    return "fault: motor driver";
        case DriveState::EmergencyStop:  return "fault: emergency stop";
        case DriveState::WrongDirection: return "fault: wheel turns the wrong way";
    }
    return "unknown";
}

DriveReadings driveReadings() {
    DriveReadings r;
    r.state = driveState();
    if (driveReady()) r.dutyPct = singleton::Motor->duty() * 100.0f;
    if (singleton::EncoderReady.load(std::memory_order_acquire) && isFresh(*singleton::Encoder)) {
        r.rpm = singleton::Encoder->latest();
    }
    if (singleton::ImuReady.load(std::memory_order_acquire) && isFresh(*singleton::Accelerometer)) {
        r.tiltDeg = tiltDeg();
        if (const auto sample = singleton::Accelerometer->latest()) {
            r.accelG = sample->accel_g;
            r.gyroDps = sample->gyro_dps;
        }
    }
    return r;
}

} // namespace drive
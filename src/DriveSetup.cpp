#include "DriveSetup.hpp"

#include "DriveSensors.hpp"

#include "nvs_flash.h"

#include <atomic>
#include <cmath>
#include <memory>
#include <thread>
#include <utility>

namespace drive {

namespace singleton {
    std::unique_ptr<physical::I2CBus> Bus = nullptr;
    std::unique_ptr<sensors::DriveRpmMeter<>> Encoder = nullptr;
    std::unique_ptr<sensors::DriveAccelerometer<>> Accelerometer = nullptr;
    ControlState State;
    std::unique_ptr<control::MotorController> Motor = nullptr;
    std::jthread AccelerometerThread;
    std::jthread EncoderThread;
    std::atomic<bool> Ready{false};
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

bool SensorSetup() {
    auto bus = physical::I2CBus::create(static_cast<gpio_num_t>(tempConfig::BUS_B_SDA_PIN), static_cast<gpio_num_t>(tempConfig::BUS_B_SCL_PIN), 1);

    if(!bus) {
        Serial.printf("DRIVE: SENSOR: I2C bus failed to initialize, error: %s\n", esp_err_to_name(bus.error()));
        return false;
    }

    singleton::Bus = std::make_unique<physical::I2CBus>(std::move(*bus));

    auto dev1 = singleton::Bus->addDevice(physical::MPU6050<physical::I2CDevice>::defaultAddress, 400'000);
    if(!dev1) {
        Serial.printf("DRIVE: SENSOR: I2C device 1 failed to initialize, error: %s\n", esp_err_to_name(dev1.error()));
        return false;
    }
    auto mpu = physical::MPU6050<physical::I2CDevice>::create(std::move(*dev1));

    if(!mpu) {
        Serial.printf("DRIVE: SENSOR: MPU6050 failed to initialize, error: %s\n", esp_err_to_name(mpu.error()));
        return false;
    }

    auto dev2 = singleton::Bus->addDevice(physical::AS5600<physical::I2CDevice>::defaultAddress, 400'000);
    if(!dev2) {
        Serial.printf("DRIVE: SENSOR: I2C device 2 failed to initialize, error: %s\n", esp_err_to_name(dev2.error()));
        return false;
    }
    
    auto as = physical::AS5600<physical::I2CDevice>::create(std::move(*dev2));
    if(!as) {
        Serial.printf("DRIVE: SENSOR: AS5600 failed to initialize, error: %s\n", esp_err_to_name(as.error()));
        return false;
    }

    if (esp_err_t err = nvs_flash_init(); err != ESP_OK) {
        Serial.printf("DRIVE: SENSOR: NVS init failed, error: %s\n", esp_err_to_name(err));
        return false;
    }

    auto bs = drive::sensors::NvsBlobStore::create("drive");
    if (!bs) {
        Serial.printf("DRIVE: SENSOR: Failed to create NVS blob store: %s\n", esp_err_to_name(bs.error()));
        return false;
    }    
    auto accel = drive::sensors::DriveAccelerometer<>::create(std::move(*mpu), *bs, drive::sensors::CalibrationMode::Calibrate, {
        .key = "imu",
        .reference = drive::sensors::kImuLevelReference,
        .samples = 64,
        .interval = std::chrono::milliseconds(10)
    });    
    auto enc = drive::sensors::DriveRpmMeter<>::create(std::move(*as), *bs, drive::sensors::CalibrationMode::Ignore, {
        .key = "enc",
        .reference = 0,
        .samples = 64,
        .interval = std::chrono::milliseconds(10)
    });

    if(!accel || !enc) {
        Serial.printf("DRIVE: SENSOR: One of the sennsor inits failed, cba...\n");
        return false;
    }

    singleton::Accelerometer =
        std::make_unique<sensors::DriveAccelerometer<>>(std::move(*accel));

    singleton::Encoder =
        std::make_unique<sensors::DriveRpmMeter<>>(std::move(*enc));
    return true;
}
} // namespace

void driveSetup() {
    if (singleton::Ready.load(std::memory_order_acquire)) {
        return;
    }

    if(!SensorSetup()) {
        Serial.printf("DRIVE: Something in sensor setup broke...\n");
        return;
    }

    auto driver = physical::MD20A::create(
        static_cast<gpio_num_t>(tempConfig::MOTOR_PWM_PIN),
        static_cast<gpio_num_t>(tempConfig::MOTOR_DIR_PIN));
    if (!driver) {
        Serial.printf("DRIVE: Motor driver failed to initialize, error: %s\n",
                      esp_err_to_name(driver.error()));
        return;
    }

    auto motor = control::MotorController::create(
        std::move(*driver), *singleton::Encoder, singleton::State);
    if (!motor) {
        Serial.printf("DRIVE: Motor controller failed to initialize, error: %s\n",
                      esp_err_to_name(motor.error()));
        return;
    }
    singleton::Motor = std::move(*motor);

    singleton::AccelerometerThread = std::jthread([](std::stop_token stop) {
        while (!stop.stop_requested()) {
            if (esp_err_t err = singleton::Accelerometer->update(); err != ESP_OK) {
                ESP_LOGE("DRIVE", "Failed to update accelerometer: %d", err);
            } else {
                checkTilt();
            }

            std::this_thread::sleep_for(tempConfig::ACCEL_DELAY);
        }
    });
    singleton::EncoderThread = std::jthread([](std::stop_token stop) {
        while (!stop.stop_requested()) {
            if (esp_err_t err = singleton::Encoder->update(); err != ESP_OK) {
                ESP_LOGE("DRIVE", "Failed to update encoder: %d", err);
            }

            std::this_thread::sleep_for(tempConfig::ENCODER_DELAY);
        }
    });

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
    if (!driveReady()) return r;

    r.dutyPct = singleton::Motor->duty() * 100.0f;
    if (isFresh(*singleton::Encoder)) r.rpm = singleton::Motor->measuredRpm();
    if (isFresh(*singleton::Accelerometer)) {
        r.tiltDeg = tiltDeg();
        if (const auto sample = singleton::Accelerometer->latest()) r.accelG = sample->accel_g;
    }
    return r;
}

} // namespace drive
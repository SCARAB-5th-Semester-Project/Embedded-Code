#include "ControlState.hpp"
#include "config.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace drive {

namespace cto = drive::config::timeouts;

namespace {

// 1 at `start`, falling in a straight line to 0 at `end`
constexpr float derate(float value, float start, float end) {
    return std::clamp(1.0f - (value - start) / (end - start), 0.0f, 1.0f);
}

} // namespace

DriveStatus ControlState::getDriveStatus() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return driveStatus;
}

DriveStatus ControlState::motorCurrentCheck(float currentA) {
    using namespace config::limits;
    const float current = std::fabs(currentA);
    CheckResult result;

    if (current > MOTOR_CURRENT_MAX_A) {
        result = {DriveHealth::ERROR, 0.0f}; // Motor cut off
    } else if (current > MOTOR_CURRENT_LIMIT_A) {
        result = {DriveHealth::LIMITED, derate(current, MOTOR_CURRENT_LIMIT_A, MOTOR_CURRENT_MAX_A)};
    }
    return updateDriveStatus(cto::TimeoutId::MotorCurrent, result);
}

DriveStatus ControlState::motorDerailCheck(float speedRpm, float currentA) {
    using namespace config::limits;
    CheckResult result;

    // fabs: reverse is a negative speed
    if (std::fabs(speedRpm) > ENCODER_SPEED_DERAIL_ && std::fabs(currentA) < MOTOR_CURRENT_DERAIL_A) {
        result = {DriveHealth::ERROR, 0.0f}; // Motor cut off
    }
    return updateDriveStatus(cto::TimeoutId::MotorDerail, result);
}

DriveStatus ControlState::motorTemperatureCheck(float temperatureC) {
    using namespace config::limits;
    CheckResult result;

    if (temperatureC > MOTOR_TEMP_MAX_C) {
        result = {DriveHealth::ERROR, 0.0f}; // Motor cut off
    } else if (temperatureC > MOTOR_TEMP_LIMIT_C) {
        result = {DriveHealth::LIMITED, derate(temperatureC, MOTOR_TEMP_LIMIT_C, MOTOR_TEMP_MAX_C)};
    }
    return updateDriveStatus(cto::TimeoutId::MotorTemp, result);
}

DriveStatus ControlState::motorStuckCheck(float speedRpm, float currentA) {
    using namespace config::limits;
    CheckResult result;

    // fabs: without it, reversing always counted as "too slow"
    if (std::fabs(currentA) > MOTOR_CURRENT_STUCK_A && std::fabs(speedRpm) < MOTOR_SPEED_STUCK_RPM) {
        result = {DriveHealth::ERROR, 0.0f}; // Motor cut off
    }
    return updateDriveStatus(cto::TimeoutId::MotorStuck, result);
}


DriveStatus ControlState::gyroSlopeCheck(float slopeD) {
    using namespace config::limits;
    bool tripped = false;
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        tripped = results_[cto::toIndex(cto::TimeoutId::GyroSlope)].health >= DriveHealth::ERROR;
    }
    CheckResult result;

    if (std::fabs(slopeD) > (tripped ? GYRO_SLOPE_CLEAR_D : GYRO_SLOPE_MAX_D)) {
        result = {DriveHealth::ERROR, 0.0f}; // Motor cut off
    }
    return updateDriveStatus(cto::TimeoutId::GyroSlope, result);
}

DriveStatus ControlState::canBusCheck(bool canBusError) {
    CheckResult result;

    if (canBusError) {
        result = {DriveHealth::ERROR, 0.0f}; // Motor cut off
    }
    return updateDriveStatus(cto::TimeoutId::CanBus, result);
}

DriveStatus ControlState::updateDriveStatus(cto::TimeoutId id, CheckResult result) {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto idx = cto::toIndex(id);
    lastChecks[idx] = now();

    const bool selfClearing = id == cto::TimeoutId::GyroSlope || id == cto::TimeoutId::CanBus;
    const bool latched = !selfClearing && results_[idx].health >= DriveHealth::ERROR;
    if (!latched) results_[idx] = result;

    DriveStatus status;
    for (std::size_t i = 0; i < kChecks; ++i) {
        const auto check = static_cast<cto::TimeoutId>(i);
        status.health = std::max(status.health, results_[i].health);
        status.limit = std::min(status.limit, results_[i].limit);
        if (results_[i].health >= DriveHealth::ERROR)
            status.driveFaults |= static_cast<uint32_t>(checkFault(check));
        if (timedOut(check))
            status.driveFaults |= static_cast<uint32_t>(timeoutFault(check));
    }
    driveStatus = status;
    return status;
}


bool ControlState::timedOut(cto::TimeoutId id) const
{
    return now() > lastChecks[cto::toIndex(id)] + config::timeouts::timeout(id);
}

constexpr DriveFault ControlState::checkFault(cto::TimeoutId id) {
    return static_cast<DriveFault>(1u << cto::toIndex(id));
}

constexpr DriveFault ControlState::timeoutFault(cto::TimeoutId id){
    static_assert(static_cast<uint32_t>(DriveFault::CanBus) == 1u << cto::toIndex(cto::TimeoutId::CanBus),
                  "DriveFault check bits must follow TimeoutId");
    static_assert(static_cast<uint32_t>(DriveFault::CanBusCTO) == 1u << (cto::toIndex(cto::TimeoutId::CanBus) + 6),
                  "DriveFault CTO bits must follow TimeoutId");
    return static_cast<DriveFault>(1u << (cto::toIndex(id) + 6));
}


} // namespace drive

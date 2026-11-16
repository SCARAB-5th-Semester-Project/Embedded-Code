#include "ControlState.hpp"
#include "Config.hpp"

#include <chrono>

namespace drive {

namespace cto = drive::config::timeouts;

DriveStatus ControlState::getDriveStatus() const {
    return driveStatus;
}

DriveStatus ControlState::motorCurrentCheck(float currentA) {
    DriveStatus newStatus{ health: DriveHealth::CRITICAL, limit: 0.0f };

    // Check if the current exceeds the maximum limit
    if (currentA > config::limits::MOTOR_CURRENT_MAX_A) {
        newStatus.health = DriveHealth::ERROR;
        newStatus.limit = 0.0f; // Motor cut off
    } else if (currentA > config::limits::MOTOR_CURRENT_LIMIT_A) {
        newStatus.health = DriveHealth::LIMITED;
        newStatus.limit = 0.0f; // TODO: Implement throttling down logic
    } else {
        newStatus.health = DriveHealth::NORMAL;
    }    
    constexpr auto idx = cto::toIndex(cto::TimeoutId::MotorCurrent);
    lastChecks[idx] = now();

    updateDriveStatus(newStatus);
    return driveStatus;
}

DriveStatus ControlState::motorDerailCheck(float speedRpm, float currentA) {
    DriveStatus newStatus{ health: DriveHealth::CRITICAL, limit: 0.0f };
    if (speedRpm > config::limits::ENCODER_SPEED_DERAIL_ && currentA < config::limits::MOTOR_CURRENT_DERAIL_A) {
        newStatus.health = DriveHealth::ERROR;
        newStatus.limit = 0.0f; // Motor cut off
    } else {
        newStatus.health = DriveHealth::NORMAL;
    }
    
    constexpr auto idx = cto::toIndex(cto::TimeoutId::MotorDerail);
    lastChecks[idx] = now();
    updateDriveStatus(newStatus);
    return driveStatus;
}

DriveStatus ControlState::motorTemperatureCheck(float temperatureC) {
    DriveStatus newStatus{ health: DriveHealth::CRITICAL, limit: 0.0f };
    
    if (temperatureC > config::limits::MOTOR_TEMP_MAX_C) {
        newStatus.health = DriveHealth::ERROR;
        newStatus.limit = 0.0f; // Motor cut off
    } else if (temperatureC > config::limits::MOTOR_TEMP_LIMIT_C) {
        newStatus.health = DriveHealth::LIMITED;
        newStatus.limit = 0.0f; // TODO: Implement throttling down logic
    } else {
        newStatus.health = DriveHealth::NORMAL;
    }
    
    constexpr auto idx = cto::toIndex(cto::TimeoutId::MotorTemp);
    lastChecks[idx] = now();    
    updateDriveStatus(newStatus);
    return driveStatus;

}

DriveStatus ControlState::motorStuckCheck(float speedRpm, float currentA) {
    DriveStatus newStatus{ health: DriveHealth::CRITICAL, limit: 0.0f };

    if (currentA > config::limits::MOTOR_CURRENT_STUCK_A && speedRpm < config::limits::MOTOR_SPEED_STUCK_RPM) {
        newStatus.health = DriveHealth::ERROR;
        newStatus.limit = 0.0f; // Motor cut off
    } else {
        newStatus.health = DriveHealth::NORMAL;
    }
    
    constexpr auto idx = cto::toIndex(cto::TimeoutId::MotorStuck);
    lastChecks[idx] = now();
    updateDriveStatus(newStatus);
    return driveStatus;

}


DriveStatus ControlState::gyroSlopeCheck(float slopeD) {
    DriveStatus newStatus{ health: DriveHealth::CRITICAL, limit: 0.0f };
    
    if (slopeD > config::limits::GYRO_SLOPE_MAX_D) {
        newStatus.health = DriveHealth::ERROR;
        newStatus.limit = 0.0f; // Motor cut off
    } else {
        newStatus.health = DriveHealth::NORMAL;
    }
    
    constexpr auto idx = cto::toIndex(cto::TimeoutId::GyroSlope);
    lastChecks[idx] = now();
    updateDriveStatus(newStatus);
    return driveStatus;
}

DriveStatus ControlState::canBusCheck(bool canBusError) {
    DriveStatus newStatus{ health: DriveHealth::CRITICAL, limit: 0.0f };
    if (canBusError) {
        newStatus.health = DriveHealth::ERROR;
        newStatus.limit = 0.0f; // Motor cut off
    } else {
        newStatus.health = DriveHealth::NORMAL;
    }
    
    constexpr auto idx = cto::toIndex(cto::TimeoutId::CanBus);
    lastChecks[idx] = now();
    updateDriveStatus(newStatus);
    return driveStatus;
}

void ControlState::updateDriveStatus(const DriveStatus& newStatus) {
    // TODO: Needs to check which is worse and all of the timestamps of the last checks
    if (newStatus.health > driveStatus.health) {
        driveStatus = newStatus;
    }

    for (std::size_t i = 0; i < cto::toIndex(cto::TimeoutId::Count); ++i) {
        const auto id = static_cast<config::timeouts::TimeoutId>(i);
        const auto timeoutBit = static_cast<uint32_t>(timeoutFault(id));

        if (now() > lastChecks[i] + config::timeouts::timeout(id))
        {
            driveStatus.driveFaults |= timeoutBit;
        }
        else
        {
            driveStatus.driveFaults &= ~timeoutBit; // do we want a clear if the check comes after timeout? TODO
        }
    }
    
    
}


inline bool ControlState::timedOut(cto::TimeoutId id) const
{
    return now() > lastChecks[cto::toIndex(id)] + config::timeouts::timeout(id);
}

constexpr DriveFault ControlState::timeoutFault(cto::TimeoutId id){
    
    return static_cast<DriveFault>(
        1u << (cto::toIndex(id) + 6)
    ); // This will require tests so that these actually match - TODO
}


} // namespace drive
#pragma once

#include <cstdint>
#include <chrono>
#include <mutex>

#include "config.hpp"

namespace drive {

enum class DriveHealth {
    NORMAL = 0, // All systems are functioning within normal parameters
    LIMITED = 1, // Some systems are functioning but with limitations (e.g., reduced speed or power)
    ERROR = 2, // One or more systems are malfunctioning and require immediate attention
    CRITICAL = 3// One or more systems are in a critical state and the robot should not operate
};

enum class DriveFault : uint32_t {
    None = 0,

    // Fail during check
    MotorCurrent = 1 << 0,
    MotorDerail = 1 << 1,
    MotorTemp = 1 << 2,
    MotorStuck = 1 << 3,
    GyroSlope = 1 << 4,
    CanBus = 1 << 5,

    // No check for some time and timed out
    MotorCurrentCTO = 1 << 6,
    MotorDerailCTO = 1 << 7,
    MotorTempCTO = 1 << 8,
    MotorStuckCTO = 1 << 9,
    GyroSlopeCTO = 1 << 10,
    CanBusCTO = 1 << 11,

};

[[nodiscard]]  
struct DriveStatus {
    DriveHealth health; // Overall health status of the drive system
    float limit = 1.0f;
    uint32_t driveFaults = 0;
};




class ControlState {

    inline config::timeouts::TimePoint now() const { 
        return config::timeouts::Clock::now(); 
    }

    public:
        DriveStatus getDriveStatus() const;


        DriveStatus motorCurrentCheck(float currentA);
        DriveStatus motorDerailCheck(float speedRpm, float currentA);
        DriveStatus motorTemperatureCheck(float temperatureC);
        DriveStatus motorStuckCheck(float speedRpm, float currentA);

        DriveStatus gyroSlopeCheck(float slopeD);
        
        DriveStatus canBusCheck(bool canBusError); // TODO: THIS CAN'T BE BOOL FFS




    private:
        DriveStatus driveStatus;
        std::array<config::timeouts::TimePoint,
            static_cast<size_t>(config::timeouts::TimeoutId::Count)>
            lastChecks;
        void updateDriveStatus(const DriveStatus& newStatus); // Updates the overall drive status based on the new status from a check
        [[nodiscard]] inline bool timedOut(config::timeouts::TimeoutId id) const;
        [[nodiscard]] constexpr DriveFault timeoutFault(config::timeouts::TimeoutId id);

        mutable std::mutex mutex_;




};


} // namespace drive
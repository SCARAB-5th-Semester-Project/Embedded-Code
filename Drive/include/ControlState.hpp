#pragma once

#include <cstdint>
#include <chrono>

#include "config.hpp"

namespace drive {

enum class DriveHealth {
    NORMAL, // All systems are functioning within normal parameters
    LIMITED, // Some systems are functioning but with limitations (e.g., reduced speed or power)
    ERROR, // One or more systems are malfunctioning and require immediate attention
    CRITICAL // One or more systems are in a critical state and the robot should not operate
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


struct DriveStatus {
    DriveHealth health; // Overall health status of the drive system
    float limit;
    uint32_t driveFaults;
};




class ControlState {

    inline config::timeouts::TimePoint now() const { 
        return config::timeouts::Clock::now(); 
    }

    public:
        DriveStatus getDriveStatus() const;


        [[nodiscard]] DriveStatus motorCurrentCheck(float currentA);
        [[nodiscard]] DriveStatus motorDerailCheck(float speedRpm, float currentA);
        [[nodiscard]] DriveStatus motorTemperatureCheck(float temperatureC);
        [[nodiscard]] DriveStatus motorStuckCheck(float speedRpm, float currentA);

        [[nodiscard]] DriveStatus gyroSlopeCheck(float slopeD);
        
        [[nodiscard]] DriveStatus canBusCheck(bool canBusError); // TODO: THIS CAN'T BE BOOL FFS




    private:
        DriveStatus driveStatus;
        std::array<config::timeouts::TimePoint,
            static_cast<size_t>(config::timeouts::TimeoutId::Count)>
            lastChecks;
        void updateDriveStatus(const DriveStatus& newStatus); // Updates the overall drive status based on the new status from a check
        [[nodiscard]] inline bool timedOut(config::timeouts::TimeoutId id) const;
        [[nodiscard]] constexpr DriveFault timeoutFault(config::timeouts::TimeoutId id);




};


} // namespace drive
#pragma once

#include <cstdint>
#include <chrono>

namespace drive {

enum class DriveHealth {
    NORMAL, // All systems are functioning within normal parameters
    LIMITED, // Some systems are functioning but with limitations (e.g., reduced speed or power)
    ERROR, // One or more systems are malfunctioning and require immediate attention
    CRITICAL // One or more systems are in a critical state and the robot should not operate
};


struct DriveStatus {
    DriveHealth health; // Overall health status of the drive system
    float limit;
};




class ControlState {
    using TimePoint = std::chrono::system_clock::time_point;
    inline TimePoint now() const { 
        return std::chrono::system_clock::now(); 
    } // system_clock VS steady_clock vs high_resolution_clock: TODO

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
        struct LastChecks {
            TimePoint lastMotorCurrentCheck;
            TimePoint lastMotorDerailCheck;
            TimePoint lastMotorTemperatureCheck;
            TimePoint lastMotorStuckCheck;
            TimePoint lastGyroSlopeCheck;
            TimePoint lastCanBusCheck;
        } lastChecks; 
        void updateDriveStatus(const DriveStatus& newStatus); // Updates the overall drive status based on the new status from a check
};


} // namespace drive
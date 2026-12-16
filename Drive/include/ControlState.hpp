#pragma once

#include <array>
#include <cstddef>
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

struct DriveStatus {
    DriveHealth health = DriveHealth::NORMAL; // Overall health status of the drive system
    float limit = 1.0f;
    uint32_t driveFaults = 0;
};




// Each check keeps its own result. The overall status is the worst health and the lowest limit of
// them, so one check recovering can't hide another one that is still failing.
// ERROR from current / derail / temperature / stuck stays until reboot.
// ERROR from the slope and the link clears once that check passes again.
// Thread-safe.
class ControlState {

    inline config::timeouts::TimePoint now() const { 
        return config::timeouts::Clock::now(); 
    }

    public:
        [[nodiscard]] DriveStatus getDriveStatus() const;


        DriveStatus motorCurrentCheck(float currentA);
        DriveStatus motorDerailCheck(float speedRpm, float currentA);
        DriveStatus motorTemperatureCheck(float temperatureC);
        DriveStatus motorStuckCheck(float speedRpm, float currentA);

        DriveStatus gyroSlopeCheck(float slopeD);
        
        DriveStatus canBusCheck(bool canBusError); // TODO: THIS CAN'T BE BOOL FFS




    private:
        static constexpr std::size_t kChecks = static_cast<std::size_t>(config::timeouts::TimeoutId::Count);

        struct CheckResult {
            DriveHealth health = DriveHealth::NORMAL;
            float limit = 1.0f; // 1 = full speed allowed, 0 = none
        };

        // Stores the result of one check, then recomputes driveStatus from all of them
        DriveStatus updateDriveStatus(config::timeouts::TimeoutId id, CheckResult result);

        // The three below expect mutex_ to be held by the caller
        [[nodiscard]] bool timedOut(config::timeouts::TimeoutId id) const;
        [[nodiscard]] static constexpr DriveFault checkFault(config::timeouts::TimeoutId id);
        [[nodiscard]] static constexpr DriveFault timeoutFault(config::timeouts::TimeoutId id);

        DriveStatus driveStatus;
        std::array<CheckResult, kChecks> results_{};
        std::array<config::timeouts::TimePoint, kChecks> lastChecks{};

        mutable std::mutex mutex_; // guards everything above




};


} // namespace drive
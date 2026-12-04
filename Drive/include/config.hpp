#pragma once

#include <chrono>
#include <utility>

namespace drive::config {

    namespace limits {
        constexpr float MOTOR_CURRENT_MAX_A = 25.0f; // Maximum current for the motors in Amperes, beyond cuts off and throws error
        constexpr float MOTOR_CURRENT_LIMIT_A = 15.0f; // Current limit for the motors in Amperes, beyond this the motor will throttle down


        // ESD is < and MCD > means derail, get the actual numbers and units for the ESD - TODO
        constexpr float ENCODER_SPEED_DERAIL_ = 25.0f; // 
        constexpr float MOTOR_CURRENT_DERAIL_A = 0.05f; // Current threshold for detecting derailment in Amperes
        
        constexpr float MOTOR_TEMP_LIMIT_C = 60.0f; // Temperature limit for the motors in Celsius, beyond this the motor will throttle down
        constexpr float MOTOR_TEMP_MAX_C = 80.0f; // Maximum temperature for the motors in Celsius, beyond this the motor will cut off and throw error

        constexpr float GYRO_SLOPE_MAX_D = 35.0f; // Maximum slope for the gyro in degrees, beyond this the robot will throw error
        
        // Too much current and too low speed means the motor is stuck, TODO: get actual numbers
        constexpr float MOTOR_CURRENT_STUCK_A = 15.0f; // Current threshold for detecting a stuck motor in Amperes
        constexpr float MOTOR_SPEED_STUCK_RPM = 0.05f; // Speed threshold for detecting a stuck motor in RPM

    }

    namespace timeouts {
        using namespace std::chrono_literals;
        using Clock = std::chrono::system_clock;  // system_clock VS steady_clock vs high_resolution_clock: TODO
        using TimePoint = Clock::time_point;
        enum class TimeoutId {
            MotorCurrent,
            MotorDerail,
            MotorTemp,
            MotorStuck,
            GyroSlope,
            CanBus,

            Count // to use it for enumerating this enum XD - makes sense, trust, also has to be last
        };
        constexpr std::size_t toIndex(TimeoutId id)
        {
            return static_cast<std::size_t>(id);
        }
        // TODO configure actual timeout numbers
        constexpr Clock::duration timeout(TimeoutId id)
        {
            using namespace std::chrono_literals;

            switch (id) {
                case TimeoutId::MotorCurrent: return 1000ms;
                case TimeoutId::MotorDerail: return 1000ns;
                case TimeoutId::MotorTemp: return 1000ms;
                case TimeoutId::MotorStuck: return 1000ms;
                case TimeoutId::GyroSlope: return 1000ms;
                case TimeoutId::CanBus: return 1000ms;
                case TimeoutId::Count: std::unreachable();
            }
            std::unreachable();
        }

    }
    namespace tasks {
        using namespace std::chrono_literals;
        constexpr std::size_t SensorControllerStackSize = 2048; // Stack size for the sensor controller task
        constexpr std::size_t SensorControllerPriority = 5; // Priority for the sensor controller task

        constexpr auto ThermometerUpdateInterval = 5s;
        constexpr auto AccelerometerUpdateInterval = 50ms; 
        constexpr auto RpmMeterUpdateInterval = 10ms;
    }

}
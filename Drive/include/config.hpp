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
        constexpr float GYRO_SLOPE_CLEAR_D = 30.0f; // Back under this the slope error clears (gap stops it flickering at the limit)
        
        // Too much current and too low speed means the motor is stuck, TODO: get actual numbers
        constexpr float MOTOR_CURRENT_STUCK_A = 15.0f; // Current threshold for detecting a stuck motor in Amperes
        constexpr float MOTOR_SPEED_STUCK_RPM = 0.05f; // Speed threshold for detecting a stuck motor in RPM

    }

    namespace timeouts {
        using namespace std::chrono_literals;
        using Clock = std::chrono::steady_clock;  // system_clock VS steady_clock vs high_resolution_clock: TODO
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
                case TimeoutId::MotorDerail: return 100h; // No check here ig
                case TimeoutId::MotorTemp: return 1000ms;
                case TimeoutId::MotorStuck: return 100h; // No check here ig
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

        constexpr std::size_t MotorControllerStackSize = 4096; // Stack size for each motor control thread
        constexpr std::size_t MotorControllerPriority = 6;     // Above the sensor task

        constexpr auto ThermometerUpdateInterval = 5s;
        constexpr auto AccelerometerUpdateInterval = 10ms; // was 50ms: sensor fusion integrates this data
        constexpr auto RpmMeterUpdateInterval = 10ms;
        constexpr auto MotorControlInterval = 10ms;     // match RpmMeterUpdateInterval
        
        constexpr std::size_t CommsTaskStackSize = 4096;
        constexpr std::size_t CommsTaskPriority  = 7;  // above motor (6) and sensor (5) tasks
        
        constexpr std::uint8_t kMainNode  = 1;
        constexpr std::uint8_t kDriveNode = 2;

        constexpr int UartBaud = 921600;
        constexpr auto LinkTimeout       = 200ms;  // no valid packet for this long => link lost (TODO tune)
        constexpr auto HeartbeatInterval = 50ms;   // main -> drive
        constexpr auto CommsPollInterval = 10ms;    // needs CONFIG_FREERTOS_HZ=1000

    }

        // Closed-loop motor control defaults (see MotorControllerConfig)
    namespace motor {
        // TODO: tune all of these on the real robot
        constexpr float MAX_RPM = 60.0f;               // RPM at duty 1.0 (feedforward scale)
        constexpr float KP = 0.002f;                    // duty per RPM of error
        constexpr float KI = 0.004f;                    // duty per (RPM * s)
        constexpr float INTEGRAL_LIMIT = 0.3f;          // max duty the integrator may contribute
        constexpr float MAX_ACCEL_RPM_PER_S = 400.0f;   // easing of the *target*
        constexpr float MAX_DUTY_SLEW_PER_S = 2.0f;     // 0 -> full takes 0.5 s
        constexpr float RPM_FILTER_ALPHA = 0.3f;        // 1 = no filtering
        constexpr float STALL_DUTY = 0.35f;             // fallback stall detection (no current sensor)
        constexpr float STALL_RPM = 1.0f;               // slower than this at STALL_DUTY = not turning (encoder noise is ~0.1-0.2 RPM)

        // --- safety cut-offs ---
        using namespace std::chrono_literals;
        constexpr auto STALL_TIMEOUT = 2000ms;          // stalled for this long => fault
        constexpr auto COMMAND_TIMEOUT = 250ms;         // no new setpoint for this long => eased stop
        constexpr auto ENCODER_MAX_AGE = 200ms;         // newest encoder sample older than this => encoder lost
        constexpr float WRONG_DIR_DUTY = 0.10f;         // wheel turning against the duty...
        constexpr float WRONG_DIR_RPM = 5.0f;           // ...faster than this...
        constexpr auto WRONG_DIR_TIMEOUT = 1000ms;      // ...for this long => fault (swapped motor wires / encoder DIR)
    }

    // IMU + encoder fusion defaults (see MotionEstimatorConfig / MotorControllerConfig)
    namespace motion {
        using namespace std::chrono_literals;
        // TODO: measure all of these on the real robot
        constexpr float METERS_PER_REV = 0.50f;          // wheel circumference
        constexpr float GRAVITY_MPS2 = 9.80665f;
        constexpr float PITCH_FILTER_TAU_S = 0.5f;       // gyro/accel crossover for pitch
        constexpr float SPEED_FILTER_TAU_S = 0.3f;       // how fast IMU speed is pulled to the encoder
        constexpr float ACCEL_TRUST_BAND_G = 0.15f;      // ignore accel pitch when |f| differs from 1 g by more
        constexpr float SLIP_RATIO_LIMIT = 0.25f;
        constexpr float SLIP_MIN_DIFF_MPS = 0.15f;
        constexpr float SLIP_MIN_SPEED_MPS = 0.2f;
        constexpr auto SLIP_DEBOUNCE = 50ms;
        constexpr auto IMU_MAX_AGE = 100ms;              // older IMU data = IMU lost
        constexpr float GRAVITY_DUTY_PER_SIN = 0.5f;     // extra duty at sin(pitch) = 1
        constexpr float GRAVITY_FADE_RPM = 30.0f;        // gravity ff fully on above this |target|
        constexpr float SLIP_BACKOFF_PER_S = 2.0f;       // traction scale falls this fast while slipping
        constexpr float SLIP_RECOVER_PER_S = 0.5f;
        constexpr float SLIP_MIN_SCALE = 0.3f;
    }

}
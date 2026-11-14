#pragma once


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


}
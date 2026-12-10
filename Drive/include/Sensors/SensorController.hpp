#pragma once
// Although I tried to use cpp stdlib to do threads as much as I could,
// default implementation still includes lot of esp-idf specific stuff, so FreeRTOS
#ifndef MOCKS_TEST
#include "../../test/Mocks/DriveSensors.hpp"
#else
#include "DriveSensors.hpp"
#endif

#include <thread>
#include <chrono>


namespace drive::sensors {

class SensorController {
    public:
        SensorController(DriveThermometer<>& thermometer, DriveAccelerometer<>& accelerometer, DriveRpmMeter<>& rpm_meter)
            : thermometer_(thermometer), accelerometer_(accelerometer), rpm_meter_(rpm_meter) {}

        ~SensorController(); // Destructor to clean up threads, but dunno if it will be used, just to be safe

        // Setup all tasks and start sensor updates, possibly moved to private and made as part of RAII, dunno yet
        void start();

        // dunno about this, possibly...
        void stop();


    private:
        DriveThermometer<>& thermometer_;
        DriveAccelerometer<>& accelerometer_;
        DriveRpmMeter<>& rpm_meter_;

        // Actual Tasks
        void thermometer_update_task(std::stop_token stop);
        void accelerometer_update_task(std::stop_token stop);
        void rpm_meter_update_task(std::stop_token stop);

        // Thread handles

        std::jthread thermometer_thread_;
        std::jthread accelerometer_thread_;
        std::jthread rpm_meter_thread_;


};

} // namespace drive::sensors
#pragma once

#include "comms/Messages.hpp"
#include "MotorController.hpp"
#include "ControlState.hpp"
#include "SensorController.hpp"


namespace drive {


// Receives dispatched messages on the comms task. Keep handlers short and non-blocking.
class DriveHandler {
public:
    DriveHandler(ControlState& state, control::MotorController& motors, sensors::SensorController& sensors)
        : state_(state), motors_(motors), sensors_(sensors) {}

    void on(const comms::msg::SetSpeed& m, const comms::Header& h);
    void on(const comms::msg::ErrorMsg& m, const comms::Header& h);
    void on(const comms::msg::Heartbeat& m, const comms::Header& h);
    void onLinkLost();
    void onLinkRestored();

private:
    ControlState& state_;
    control::MotorController& motors_;
    sensors::SensorController& sensors_;
};

}  // namespace drive
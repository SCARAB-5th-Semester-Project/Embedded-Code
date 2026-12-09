#include "DriveHandler.hpp"

#include "ControlState.hpp"
// #include "MotorController.hpp"   // adapt to your headers
// #include "SensorController.hpp"

#include <cstdio>

namespace drive {

void DriveHandler::on(const comms::msg::SetSpeed& m, const comms::Header&) {
    motors_.setSpeed(m.speed);
    (void)m;
}

void DriveHandler::on(const comms::msg::ErrorMsg& m, const comms::Header&) {
    // TODO: needs a new ControlState entry point, see notes (external/remote faults).
    // state_.externalFault(m.faults, static_cast<DriveHealth>(m.health), m.limit);

    (void)m;
    printf("Error message received: %ld\n", m.faults);
}

void DriveHandler::on(const comms::msg::Heartbeat& m, const comms::Header&) {
    if (m.protocolVersion != comms::msg::Heartbeat::kProtocolVersion) {
        // state_.externalFault(...)  // firmware mismatch: refuse to drive
        return;
    }
    state_.canBusCheck(false);  // reset CAN bus timeout
}

void DriveHandler::onLinkLost()     { 
    state_.canBusCheck(true);  // TODO: this is a hack, but we don't have a better way to detect link loss yet
}
void DriveHandler::onLinkRestored() { 
    state_.canBusCheck(false);
 }

}  // namespace drive
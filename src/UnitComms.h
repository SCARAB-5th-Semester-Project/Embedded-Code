#pragma once
// ESP-NOW side of the coordination. The logic is in lib/UnitLink.
#include <Arduino.h>

namespace unitcomms {

// Call once, after the setup was confirmed. The role does not change until a reboot.
bool begin(bool isMaster, bool isLeft);
bool started();

// Call every loop(). For the master, `radioOk`, `forward` and `turn` (positive = left) come from the
// radio. Slaves ignore them.
void update(bool radioOk, float forward, float turn, uint8_t driveState);

// This unit's track speed for now. false = stop.
bool trackCommand(float& speed);

void report(Print& out);

} // namespace unitcomms

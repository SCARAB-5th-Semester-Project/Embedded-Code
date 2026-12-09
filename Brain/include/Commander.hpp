#pragma once

// RC sticks -> drive request (the "remoteTask" of the design, as a plain class for now).
//
//   brain::Commander commander;
//   every ~20 ms:   auto req = commander.update(board.rc());     // v, w in -1..+1, armed, link
//
// Channel plan (model slot 08 "SCARAB", see the radio notes):
//   CH1 right stick left/right  -> turn      CH2 right stick up/down -> throttle      CH3 SH button -> arm
// Sign convention (same as drivelink::mix): v + = forward, w + = turn LEFT, so stick-right gives w < 0.
//
// Safety rules, all in update():
//  - no link, or the receiver is in failsafe (the decoder drops failsafe frames) -> v = w = 0, disarmed
//  - starts DISARMED. A press of SH arms it, but only with the link up and the throttle stick centred.
//    Another press disarms. Not armed -> v = w = 0, whatever the sticks do.
// If forward turns out backwards or left/right is swapped, flip it in the mixer config in main.cpp
// (drivelink::MixConfig), not here.

#include <atomic>
#include <cstdint>

#include "SbusReceiver.h"

namespace brain {

struct DriveRequest {
    float v = 0;            // forward speed, -1..+1
    float w = 0;            // turn rate, -1..+1, + = left
    bool  armed = false;
    bool  linkOk = false;
    const char* note = "disarmed";   // why we are (not) driving, for the live view
};

class Commander {
public:
    static constexpr int kSteerCh = 1;       // CH1: stick left/right
    static constexpr int kThrottleCh = 2;    // CH2: stick up/down
    static constexpr int kArmCh = 3;         // CH3: SH spring-loaded button
    static constexpr float kArmMaxThrottle = 0.10f;   // throttle must be this close to centre to arm

    DriveRequest update(sbus::Receiver* rc);

    bool armed() const { return armed_.load(); }

private:
    std::atomic<bool> armed_{false};
    bool buttonWas_ = false;
};

} // namespace brain

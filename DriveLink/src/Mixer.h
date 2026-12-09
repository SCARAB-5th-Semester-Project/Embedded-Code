// Mixer.h - (v, w) -> left/right track values. No hardware in here.
//
// v = forward speed, -1..+1 (+ = forward).   w = turn rate, -1..+1 (+ = turn LEFT, as in the design notes).
// Skid-steer / arcade mixing:  left = v - w,  right = v + w. If either is beyond +-1, both are divided
// by the larger one, so the turn ratio stays right and nothing is clipped.
//   v = 0.5, w = 0     -> 0.5 / 0.5    straight
//   v = 0,   w = 1     -> -1 / +1      spin on the spot (left turn: right track forward)
//   v = 1,   w = 0.5   -> 0.5 / 1.5 -> scaled to 0.33 / 1.0
// The real vehicle turns less than this (tracks slip); the fix is the chi factor / gyro loop (later).
#pragma once
#include <stdint.h>

namespace drivelink {

struct MixConfig {
  bool  invertThrottle = false;   // flip if stick-up drives backwards
  bool  invertTurn = false;       // flip if stick-right turns left
  float turnGain = 1.0f;          // scales w before mixing (0..1 softens the turn)
};

struct Tracks {
  float left = 0;                 // -1..+1
  float right = 0;
};

Tracks mix(float v, float w, const MixConfig &cfg = MixConfig());

// -1..+1 -> -1000..+1000 (clamped), the unit used on the wire.
int16_t toWire(float x);

}  // namespace drivelink

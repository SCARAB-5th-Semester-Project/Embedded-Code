// SbusDecoder.h - turns validated frames into something an application can use:
// filtered raw values, -1..+1 axes with deadband and calibrated centre, switch states,
// and a "link is alive" flag. It never touches hardware; you pass the time in.
//
// Channels are numbered 1..16, the same as on the radio.
#pragma once
#include "SbusFrame.h"

namespace sbus {

struct DecoderConfig {
  uint16_t validateMask = 0x00FF;   // channels range-checked on every frame (bit0 = CH1). Default CH1..CH8.
  float    deadband     = 0.05f;    // axis() ignores this fraction of travel around the centre
  uint16_t switchOn     = 1400;     // on(): turns on above this raw value...
  uint16_t switchOff    = 1000;     // ...and off below this one (hysteresis)
  uint32_t timeoutMs    = 150;      // connected() is false if no good frame for this long
};

class Decoder {
 public:
  explicit Decoder(const DecoderConfig &cfg = DecoderConfig());

  // Offer a parsed frame. Returns true if it was accepted. Rejected: failsafe or
  // frame-lost flag set, or a checked channel outside the SBUS range (corruption).
  bool push(const Frame &f, uint32_t nowMs);

  bool connected(uint32_t nowMs) const;

  // Values are the median of the last 3 accepted frames (removes single-frame spikes).
  uint16_t raw(int ch) const;           // 172..1811
  float    axisRaw(int ch) const;       // -1..+1 around the centre, no deadband
  float    axis(int ch) const;          // -1..+1, deadband applied and rescaled
  bool     on(int ch) const;            // 2-state switch/button with hysteresis
  int      position3(int ch) const;     // 3-position switch: 0 = low, 1 = middle, 2 = high

  // Measure where a stick really rests: averages the next `frames` accepted frames for
  // the channels in chMask and uses that as their centre. Keep the sticks untouched.
  void     startCalibration(uint16_t chMask, uint16_t frames = 40);
  bool     calibrating() const { return calFrames_ != 0; }
  uint16_t centre(int ch) const;

  uint32_t framesAccepted() const { return accepted_; }
  uint32_t framesRejected() const { return rejected_; }

 private:
  static bool validCh(int ch) { return ch >= 1 && ch <= kChannels; }

  DecoderConfig cfg_;
  uint16_t hist_[kChannels][3];
  uint8_t  histCount_ = 0;
  uint16_t med_[kChannels];
  uint16_t centre_[kChannels];
  uint16_t onMask_ = 0;

  uint16_t calMask_ = 0, calFrames_ = 0, calN_ = 0;
  uint32_t calSum_[kChannels];

  bool     everGood_ = false;
  uint32_t lastGoodMs_ = 0;
  uint32_t accepted_ = 0, rejected_ = 0;
};

}  // namespace sbus

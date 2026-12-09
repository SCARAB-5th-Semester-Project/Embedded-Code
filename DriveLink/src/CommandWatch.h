// CommandWatch.h - the DRIVE side's safety rule: "no valid command for X ms -> stop".
// Feed it every frame that arrives; ask it what the motors should do right now.
// It ignores frames that are corrupt, wrong id, or older/repeated (by the rolling counter),
// counts the ones that went missing, and answers zero when the last good command is too old
// or when the brain says "not armed". No hardware: pass the time in.
#pragma once
#include <stdint.h>

#include "LinkFrame.h"

namespace drivelink {

enum class Reason : uint8_t { Ok, NeverReceived, TimedOut, NotArmed };

struct Output {
  int16_t left = 0;        // what to drive now, -1000..+1000
  int16_t right = 0;
  Reason  reason = Reason::NeverReceived;
  bool    drive() const { return reason == Reason::Ok; }
};

class CommandWatch {
 public:
  explicit CommandWatch(uint32_t timeoutMs = 100) : timeoutMs_(timeoutMs) {}

  // Returns true if this frame was a new, valid command (and was accepted).
  bool feed(const Frame &f, uint32_t nowMs);

  Output current(uint32_t nowMs) const;

  uint32_t accepted() const { return accepted_; }
  uint32_t missed() const { return missed_; }       // counter gaps: commands that never arrived
  uint32_t ignored() const { return ignored_; }     // repeated / old / wrong-id frames
  uint8_t  lastCounter() const { return last_.counter; }
  uint32_t ageMs(uint32_t nowMs) const { return haveAny_ ? nowMs - lastMs_ : 0xFFFFFFFFu; }

 private:
  uint32_t timeoutMs_;
  bool     haveAny_ = false;
  Command  last_;
  uint32_t lastMs_ = 0;
  uint32_t accepted_ = 0, missed_ = 0, ignored_ = 0;
};

}  // namespace drivelink

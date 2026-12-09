// Transport.h - how frames get from the Brain to a Drive. The rest of the code only sees this,
// so ESP-NOW (testing, no CAN yet) can be swapped for CAN without touching anything else.
#pragma once
#include "LinkFrame.h"

namespace drivelink {

class Transport {
 public:
  virtual ~Transport() = default;
  virtual bool send(const Frame &f) = 0;       // false if it could not be queued
  virtual bool receive(Frame &out) = 0;        // non-blocking: false if nothing is waiting
};

}  // namespace drivelink

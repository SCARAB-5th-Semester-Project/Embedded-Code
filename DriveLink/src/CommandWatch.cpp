#include "CommandWatch.h"

namespace drivelink {

bool CommandWatch::feed(const Frame &f, uint32_t nowMs) {
  Command c;
  if (!decode(f, c)) {
    ignored_++;
    return false;
  }
  if (haveAny_) {
    // Counter step 1..127 = newer (127 steps ahead still counts as "newer"), anything else is old or a repeat.
    const uint8_t step = static_cast<uint8_t>(c.counter - last_.counter);
    if (step == 0 || step > 127) {
      ignored_++;
      return false;
    }
    missed_ += static_cast<uint32_t>(step - 1);
  }
  last_ = c;
  lastMs_ = nowMs;
  haveAny_ = true;
  accepted_++;
  return true;
}

Output CommandWatch::current(uint32_t nowMs) const {
  Output o;
  if (!haveAny_) {
    o.reason = Reason::NeverReceived;
    return o;
  }
  if (nowMs - lastMs_ > timeoutMs_) {
    o.reason = Reason::TimedOut;
    return o;
  }
  if (!last_.armed) {
    o.reason = Reason::NotArmed;
    return o;
  }
  o.left = last_.left;
  o.right = last_.right;
  o.reason = Reason::Ok;
  return o;
}

}  // namespace drivelink

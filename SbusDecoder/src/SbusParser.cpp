#include "SbusParser.h"
#include <string.h>

namespace sbus {

bool Parser::feed(uint8_t byte) {
  if (state_ == kSearching) {
    memmove(win_, win_ + 1, kFrameSize - 1);
    win_[kFrameSize - 1] = byte;
    if (filled_ < kFrameSize) filled_++;
    if (filled_ == kFrameSize && isFrame(win_)) {
      state_ = kConfirming;          // candidate found: the next 25 bytes must be a frame too
      n_ = 0;
    }
    return false;
  }

  buf_[n_++] = byte;                 // kConfirming or kLocked: collect an aligned frame
  if (n_ < kFrameSize) return false;
  n_ = 0;

  if (unpack(buf_, frame_)) {
    state_ = kLocked;
    count_++;
    return true;
  }

  // Not a frame: drop the lock and keep searching, starting from these 25 bytes.
  memcpy(win_, buf_, kFrameSize);
  filled_ = kFrameSize;
  state_ = kSearching;
  return false;
}

void Parser::reset() {
  state_ = kSearching;
  filled_ = 0;
  n_ = 0;
  count_ = 0;
}

}  // namespace sbus

// SbusParser.h - turns a stream of bytes into frames.
// Feed it every byte you receive, in order.
//
// How it finds frames (by content, no timing needed):
//   1. SEARCHING : slide a 25-byte window over the bytes until it looks like 0x0F ... 0x00.
//   2. CONFIRMING: take the next 25 bytes; if they look like a frame too, we are in sync.
//                  (Needed because the zero padding in real frames can fake a frame.)
//   3. LOCKED    : read aligned 25-byte frames. A frame that fails its shape check drops
//                  the lock and goes back to searching.
// So a stream that starts mid-frame costs about two frames (~36 ms) before the first output.
#pragma once
#include "SbusFrame.h"

namespace sbus {

class Parser {
 public:
  // Returns true when this byte completed a valid, in-sync frame; read it with frame().
  bool feed(uint8_t byte);

  const Frame &frame() const { return frame_; }
  uint32_t framesParsed() const { return count_; }
  bool     locked() const { return state_ == kLocked; }
  void     reset();

 private:
  enum State : uint8_t { kSearching, kConfirming, kLocked };

  State    state_ = kSearching;
  uint8_t  win_[kFrameSize] = {0};   // sliding window while searching
  uint8_t  filled_ = 0;
  uint8_t  buf_[kFrameSize] = {0};   // aligned frame being collected
  uint8_t  n_ = 0;
  Frame    frame_ = {};
  uint32_t count_ = 0;
};

}  // namespace sbus

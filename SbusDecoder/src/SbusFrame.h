// SbusFrame.h - the SBUS frame format: constants, the Frame struct, pack/unpack.
// No Arduino calls in here, so it builds on a PC as well.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace sbus {

constexpr size_t   kFrameSize = 25;      // 1 start + 22 data + 1 flags + 1 end
constexpr uint8_t  kStartByte = 0x0F;
constexpr uint8_t  kEndByte   = 0x00;
constexpr int      kChannels  = 16;

// Raw channel values (11 bit). +/-100% on the radio = kMin..kMax, centre = kMid.
constexpr uint16_t kMin = 172;
constexpr uint16_t kMid = 992;
constexpr uint16_t kMax = 1811;

// Bits of the flags byte (byte 23 of the frame)
constexpr uint8_t kFlagCh17      = 0x01;
constexpr uint8_t kFlagCh18      = 0x02;
constexpr uint8_t kFlagFrameLost = 0x04;
constexpr uint8_t kFlagFailsafe  = 0x08;

struct Frame {
  uint16_t ch[kChannels];   // ch[0] is CH1
  uint8_t  flags;

  bool frameLost() const { return (flags & kFlagFrameLost) != 0; }
  bool failsafe()  const { return (flags & kFlagFailsafe) != 0; }
  bool digital17() const { return (flags & kFlagCh17) != 0; }
  bool digital18() const { return (flags & kFlagCh18) != 0; }
};

// True if the 25 bytes have the shape of a frame (start 0x0F, end 0x00, flags top nibble clear).
bool isFrame(const uint8_t raw[kFrameSize]);

// Raw 25 bytes -> Frame. Returns false (and leaves `out` untouched) if the bytes are
// not a structurally valid frame: start byte 0x0F, end byte 0x00, top nibble of flags clear.
bool unpack(const uint8_t raw[kFrameSize], Frame &out);

// Frame -> raw 25 bytes (used by tests and by anything that wants to fake a receiver).
void pack(const Frame &in, uint8_t raw[kFrameSize]);

}  // namespace sbus

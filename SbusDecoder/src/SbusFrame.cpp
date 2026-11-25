#include "SbusFrame.h"
#include <string.h>

namespace sbus {

bool isFrame(const uint8_t raw[kFrameSize]) {
  return raw[0] == kStartByte && raw[kFrameSize - 1] == kEndByte && (raw[23] & 0xF0) == 0;
}

bool unpack(const uint8_t raw[kFrameSize], Frame &out) {
  if (!isFrame(raw)) return false;

  // The 16 channels sit back to back on a 176-bit "tape" starting at the LSB of byte 1,
  // 11 bits each, least significant bit first.
  int bit = 0;
  for (int c = 0; c < kChannels; c++) {
    uint16_t v = 0;
    for (int i = 0; i < 11; i++, bit++) {
      v |= (uint16_t)(((raw[1 + (bit >> 3)] >> (bit & 7)) & 1) << i);
    }
    out.ch[c] = v;
  }
  out.flags = raw[23];
  return true;
}

void pack(const Frame &in, uint8_t raw[kFrameSize]) {
  memset(raw, 0, kFrameSize);
  raw[0] = kStartByte;
  int bit = 0;
  for (int c = 0; c < kChannels; c++) {
    for (int i = 0; i < 11; i++, bit++) {
      if ((in.ch[c] >> i) & 1) raw[1 + (bit >> 3)] |= (uint8_t)(1 << (bit & 7));
    }
  }
  raw[23] = in.flags & 0x0F;
  raw[kFrameSize - 1] = kEndByte;
}

}  // namespace sbus

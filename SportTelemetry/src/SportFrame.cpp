#include "SportFrame.h"

namespace sport {

static const uint8_t kPollIdTable[kPhysicalIds] = {
    0x00, 0xA1, 0x22, 0x83, 0xE4, 0x45, 0xC6, 0x67, 0x48, 0xE9, 0x6A, 0xCB, 0xAC, 0x0D,
    0x8E, 0x2F, 0xD0, 0x71, 0xF2, 0x53, 0x34, 0x95, 0x16, 0xB7, 0x98, 0x39, 0xBA, 0x1B};

uint8_t pollId(int physicalId) {
  return (physicalId >= 0 && physicalId < kPhysicalIds) ? kPollIdTable[physicalId] : 0xFF;
}

uint8_t crc(const uint8_t *data, int n) {
  uint16_t s = 0;
  for (int i = 0; i < n; i++) {
    s += data[i];
    s += s >> 8;
    s &= 0xFF;
  }
  return static_cast<uint8_t>(0xFF - s);
}

int buildFrame(uint16_t appId, uint32_t value, uint8_t *out) {
  uint8_t raw[8];
  raw[0] = kDataFrame;
  raw[1] = static_cast<uint8_t>(appId & 0xFF);
  raw[2] = static_cast<uint8_t>(appId >> 8);
  raw[3] = static_cast<uint8_t>(value);
  raw[4] = static_cast<uint8_t>(value >> 8);
  raw[5] = static_cast<uint8_t>(value >> 16);
  raw[6] = static_cast<uint8_t>(value >> 24);
  raw[7] = crc(raw, 7);
  int n = 0;
  for (int i = 0; i < 8; i++) {
    if (raw[i] == 0x7E || raw[i] == 0x7D) {
      out[n++] = 0x7D;
      out[n++] = raw[i] ^ 0x20;
    } else {
      out[n++] = raw[i];
    }
  }
  return n;
}

int buildEmptyFrame(uint8_t *out) {
  for (int i = 0; i < 7; i++) out[i] = 0x00;
  out[7] = 0xFF;
  return 8;
}

}  // namespace sport

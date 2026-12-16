#include "SportFrame.h"

#include <math.h>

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

namespace value {

static uint32_t rounded(double v) { return static_cast<uint32_t>(static_cast<int32_t>(lround(v))); }

// Size in 1/10000 minute in bits 0..29, bit 30 = south / west, bit 31 = longitude
static uint32_t coordinate(double deg, bool longitude) {
  uint32_t v = static_cast<uint32_t>(lround(fabs(deg) * 60.0 * 10000.0)) & 0x3FFFFFFFu;
  if (deg < 0) v |= 1u << 30;
  if (longitude) v |= 1u << 31;
  return v;
}

uint32_t whole(float v) { return rounded(v); }
uint32_t accel(float g) { return rounded(g * 100.0); }
uint32_t gpsLat(double deg) { return coordinate(deg, false); }
uint32_t gpsLon(double deg) { return coordinate(deg, true); }
uint32_t gpsAlt(float metres) { return rounded(metres * 100.0); }
uint32_t gpsSpeed(float metresPerSecond) { return rounded(metresPerSecond * 1.943844 * 1000.0); }  // knots * 1000
uint32_t gpsCourse(float deg) { return rounded(deg * 100.0); }

}  // namespace value

}  // namespace sport

#include "LinkFrame.h"

namespace drivelink {

namespace {
void putI16(uint8_t *p, int16_t v) {
  const uint16_t u = static_cast<uint16_t>(v);
  p[0] = static_cast<uint8_t>(u & 0xFF);
  p[1] = static_cast<uint8_t>(u >> 8);
}
int16_t getI16(const uint8_t *p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}
}  // namespace

Frame encode(const Command &c) {
  Frame f;
  f.id = kIdCommand;
  f.len = 6;
  putI16(&f.data[0], c.left);
  putI16(&f.data[2], c.right);
  f.data[4] = c.armed ? kFlagArmed : 0;
  f.data[5] = c.counter;
  return f;
}

bool decode(const Frame &f, Command &out) {
  if (f.id != kIdCommand || f.len != 6) return false;
  out.left = getI16(&f.data[0]);
  out.right = getI16(&f.data[2]);
  out.armed = (f.data[4] & kFlagArmed) != 0;
  out.counter = f.data[5];
  return true;
}

Frame encode(const DriveState &s) {
  Frame f;
  f.id = kIdDriveState;
  f.len = 6;
  putI16(&f.data[0], s.left);
  putI16(&f.data[2], s.right);
  f.data[4] = s.faults;
  f.data[5] = s.counter;
  return f;
}

bool decode(const Frame &f, DriveState &out) {
  if (f.id != kIdDriveState || f.len != 6) return false;
  out.left = getI16(&f.data[0]);
  out.right = getI16(&f.data[2]);
  out.faults = f.data[4];
  out.counter = f.data[5];
  return true;
}

uint8_t crc8(const uint8_t *data, size_t n) {
  uint8_t crc = 0;
  for (size_t i = 0; i < n; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
  }
  return crc;
}

size_t packWire(const Frame &f, uint8_t out[kMaxWire]) {
  const uint8_t len = f.len > kMaxData ? kMaxData : f.len;
  out[0] = static_cast<uint8_t>(f.id & 0xFF);
  out[1] = static_cast<uint8_t>(f.id >> 8);
  out[2] = len;
  for (uint8_t i = 0; i < len; i++) out[3 + i] = f.data[i];
  out[3 + len] = crc8(out, 3u + len);
  return 4u + len;
}

bool unpackWire(const uint8_t *bytes, size_t n, Frame &out) {
  if (n < 4 || n > static_cast<size_t>(kMaxWire)) return false;
  const uint8_t len = bytes[2];
  if (len > kMaxData || n != 4u + len) return false;
  if (crc8(bytes, 3u + len) != bytes[3 + len]) return false;
  out = Frame();
  out.id = static_cast<uint16_t>(bytes[0] | (bytes[1] << 8));
  out.len = len;
  for (uint8_t i = 0; i < len; i++) out.data[i] = bytes[3 + i];
  return true;
}

}  // namespace drivelink

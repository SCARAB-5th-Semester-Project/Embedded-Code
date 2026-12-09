// LinkFrame.h - the messages between Brain and Drive, shaped like classic CAN frames
// (11-bit ID, 0..8 data bytes) so the same bytes can go over CAN later. No hardware in here.
//
// IDs follow SCARAB_Design_Notes.md section 4 (lower ID = higher priority):
//     0x100  brain -> drive   left, right, flags, counter        (50 Hz, even when nothing changes)
//     0x180  drive -> brain   measured left, right, faults, counter echo
//
// Data layout, little endian:
//     0x100:  [0..1] left  int16   [2..3] right int16   [4] flags   [5] counter
//     0x180:  [0..1] left  int16   [2..3] right int16   [4] faults  [5] counter of the command it answers
// left / right: -1000..+1000 = -100%..+100% of full speed (percent x 10). The counter wraps at 255.
//
// Over ESP-NOW (no CAN hardware) a frame travels as   id lo, id hi, len, data..., crc8   (4..12 bytes).
// CAN does its own CRC, so only the ESP-NOW wire format has the extra byte.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace drivelink {

constexpr uint16_t kIdEstop      = 0x010;
constexpr uint16_t kIdCommand    = 0x100;
constexpr uint16_t kIdDriveState = 0x180;

constexpr int kMaxData  = 8;
constexpr int kMaxWire  = 3 + kMaxData + 1;

constexpr uint8_t kFlagArmed = 0x01;

struct Frame {
  uint16_t id = 0;
  uint8_t  len = 0;
  uint8_t  data[kMaxData] = {0};
};

// What the brain asks of one drive.
struct Command {
  int16_t left = 0;      // -1000..+1000
  int16_t right = 0;
  bool    armed = false;
  uint8_t counter = 0;
};

// What a drive reports back.
struct DriveState {
  int16_t left = 0;
  int16_t right = 0;
  uint8_t faults = 0;
  uint8_t counter = 0;   // counter of the command this answers
};

Frame encode(const Command &c);
bool  decode(const Frame &f, Command &out);      // false if the id or length is wrong

Frame encode(const DriveState &s);
bool  decode(const Frame &f, DriveState &out);

// ESP-NOW wire format. unpackWire() returns false for a wrong length, a bad length byte or a bad CRC.
size_t packWire(const Frame &f, uint8_t out[kMaxWire]);
bool   unpackWire(const uint8_t *bytes, size_t n, Frame &out);

uint8_t crc8(const uint8_t *data, size_t n);     // polynomial 0x07

}  // namespace drivelink

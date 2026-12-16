// SportFrame.h - the S.Port bytes, no hardware. Builds the 8-byte data frame a sensor sends back
// when the receiver polls it, and knows the poll ID bytes. Plain C++11, tests run on a PC.
//
// How S.Port works: the receiver is the master. About every 12 ms it sends 0x7E followed by one
// "poll ID" byte (physical sensor ID 0..27 plus 3 check bits). A sensor answers only when its own
// ID is polled, with one data frame:
//     0x10 | appId lo | appId hi | value b0 b1 b2 b3 (little endian) | checksum
// The radio shows it as a sensor named by appId. 0x7E and 0x7D inside the frame are "stuffed"
// on the wire as 0x7D, (byte ^ 0x20), so a frame is 8..16 bytes long. The checksum is computed
// over the 7 bytes before stuffing.
#pragma once
#include <stdint.h>

namespace sport {

constexpr int     kMaxFrameBytes = 16;   // 8 bytes, every one of them stuffed
constexpr int     kPhysicalIds   = 28;   // physical IDs 0..27
constexpr uint8_t kPollMarker    = 0x7E; // first byte of every poll
constexpr uint8_t kDataFrame     = 0x10; // type byte of a normal data frame

// Application IDs (what the radio calls the sensor). These are the ones checked on a Taranis X9D+.
namespace appid {
constexpr uint16_t Temp1     = 0x0400;   // plain number shown as Tmp1
constexpr uint16_t Temp2     = 0x0410;   // plain number shown as Tmp2
constexpr uint16_t Rpm       = 0x0500;   // whole rpm, signed
constexpr uint16_t AccX      = 0x0700;   // g * 100, signed
constexpr uint16_t AccY      = 0x0710;
constexpr uint16_t AccZ      = 0x0720;
constexpr uint16_t GpsLatLon = 0x0800;   // latitude and longitude use the same ID (bit 31 tells which)
constexpr uint16_t GpsAlt    = 0x0820;   // centimetres
constexpr uint16_t GpsSpeed  = 0x0830;   // knots * 1000
constexpr uint16_t GpsCourse = 0x0840;   // degrees * 100
constexpr uint16_t Custom    = 0x5100;   // 0x5100..0x52FF: free for own sensors. The radio knows no name,
                                         // unit or decimals for these, so send whole numbers.
}  // namespace appid

// Real-world value -> the 32-bit number the radio expects for that ID. The scaling is the one in the
// OpenTX 2.2 source (radio/src/telemetry/frsky_sport.cpp). Pass finite numbers only.
namespace value {
uint32_t whole(float v);              // Rpm, Custom
uint32_t accel(float g);              // AccX / AccY / AccZ
uint32_t gpsLat(double deg);          // + north. Both use GpsLatLon
uint32_t gpsLon(double deg);          // + east
uint32_t gpsAlt(float metres);
uint32_t gpsSpeed(float metresPerSecond);
uint32_t gpsCourse(float deg);        // 0..360
}  // namespace value

// Poll ID byte on the wire for physical ID 0..27 (e.g. 13 -> 0x0D, 2 -> 0x22). 0xFF if out of range.
uint8_t pollId(int physicalId);

// S.Port checksum: add the bytes with the carry folded back in, then 0xFF - sum.
uint8_t crc(const uint8_t *data, int n);

// Writes the stuffed data frame for (appId, value) into out (room for kMaxFrameBytes). Returns its length.
int buildFrame(uint16_t appId, uint32_t value, uint8_t *out);

// Writes the "nothing to report" frame (type 0, ID 0, value 0, checksum 0xFF). Returns 8.
int buildEmptyFrame(uint8_t *out);

}  // namespace sport

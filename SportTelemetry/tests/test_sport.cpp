// PC test for the portable part. The expected bytes are frames that were sent from the bench
// sketch and read back from the wire / seen on the radio (RX8R-Pro + Taranis X9D+).
#include <cstdio>
#include <cstring>

#include "SportFrame.h"

static int failures = 0;
static void check(const char *name, bool ok) {
  printf("%s %s\n", ok ? "ok  " : "FAIL", name);
  if (!ok) failures++;
}
// What the radio does with a GpsLatLon value (OpenTX 2.2, frsky_sport.cpp): micro-degrees + which one
static bool radioGps(uint32_t data, int32_t &microDeg) {
  microDeg = static_cast<int32_t>(data & 0x3fffffff);
  if (data & (1u << 30)) microDeg = -microDeg;
  microDeg = (microDeg * 5) / 3;
  return (data & (1u << 31)) != 0;  // true = longitude
}
static bool near(int32_t a, int32_t b) { return a - b <= 2 && b - a <= 2; }
static bool same(const uint8_t *a, int na, const uint8_t *b, int nb) { return na == nb && memcmp(a, b, na) == 0; }

int main() {
  uint8_t out[sport::kMaxFrameBytes];
  int n;

  // GPS latitude packed value 33000095, from the capture
  n = sport::buildFrame(sport::appid::GpsLatLon, 33000095u, out);
  const uint8_t lat[] = {0x10, 0x00, 0x08, 0x9F, 0x8A, 0xF7, 0x01, 0xC4};
  check("lat frame", same(out, n, lat, 8));

  // speed 1345
  n = sport::buildFrame(sport::appid::GpsSpeed, 1345, out);
  const uint8_t spd[] = {0x10, 0x30, 0x08, 0x41, 0x05, 0x00, 0x00, 0x71};
  check("speed frame", same(out, n, spd, 8));

  // speed 1332: the checksum comes out as 0x7E and must be stuffed as 7D 5E
  n = sport::buildFrame(sport::appid::GpsSpeed, 1332, out);
  const uint8_t stuffed[] = {0x10, 0x30, 0x08, 0x34, 0x05, 0x00, 0x00, 0x7D, 0x5E};
  check("stuffed checksum", same(out, n, stuffed, 9));

  // altitude 1955 cm
  n = sport::buildFrame(sport::appid::GpsAlt, 1955, out);
  const uint8_t alt[] = {0x10, 0x20, 0x08, 0xA3, 0x07, 0x00, 0x00, 0x1D};
  check("alt frame", same(out, n, alt, 8));

  // worst case: every byte needs stuffing -> 16 bytes max
  n = sport::buildFrame(0x7E7E, 0x7E7E7E7Eu, out);
  check("never longer than kMaxFrameBytes", n <= sport::kMaxFrameBytes);

  // frame checksum: all bytes including the checksum add up (with carry folded) to 0xFF
  {
    uint8_t raw[8] = {0x10, 0x00, 0x08, 0x9F, 0x8A, 0xF7, 0x01, 0xC4};
    uint16_t s = 0;
    for (int i = 0; i < 8; i++) { s += raw[i]; s += s >> 8; s &= 0xFF; }
    check("bytes + checksum fold to 0xFF", s == 0xFF);
  }

  // poll IDs seen on the wire from the receiver
  check("poll id 13 = 0x0D", sport::pollId(13) == 0x0D);
  check("poll id 2 = 0x22", sport::pollId(2) == 0x22);
  check("poll id 0 = 0x00", sport::pollId(0) == 0x00);
  check("poll id 27 = 0x1B", sport::pollId(27) == 0x1B);
  check("poll id out of range", sport::pollId(28) == 0xFF && sport::pollId(-1) == 0xFF);

  n = sport::buildEmptyFrame(out);
  const uint8_t empty[] = {0, 0, 0, 0, 0, 0, 0, 0xFF};
  check("empty frame", same(out, n, empty, 8));

  // value scaling
  namespace v = sport::value;
  check("rpm rounds, keeps sign", v::whole(31.6f) == 32u && v::whole(-31.6f) == static_cast<uint32_t>(-32));
  check("accel g * 100", v::accel(0.98f) == 98u && v::accel(-1.5f) == static_cast<uint32_t>(-150));
  check("lat matches the bench capture", v::gpsLat(33000095.0 / 600000.0) == 33000095u);
  check("altitude cm, speed knots * 1000, course * 100",
        v::gpsAlt(19.55f) == 1955u && v::gpsSpeed(1.0f) == 1944u && v::gpsCourse(271.5f) == 27150u);
  int32_t md;
  check("radio reads north", !radioGps(v::gpsLat(54.913), md) && near(md, 54913000));
  check("radio reads south", !radioGps(v::gpsLat(-33.8568), md) && near(md, -33856800));
  check("radio reads east", radioGps(v::gpsLon(9.792), md) && near(md, 9792000));
  check("radio reads west", radioGps(v::gpsLon(-179.9999), md) && near(md, -179999900));

  printf(failures ? "\n%d FAILED\n" : "\nall passed\n", failures);
  return failures ? 1 : 0;
}

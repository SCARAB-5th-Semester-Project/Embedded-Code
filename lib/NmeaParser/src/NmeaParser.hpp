#pragma once

// Turns the GPS text stream (NMEA sentences) into a position fix. Plain C++, no ESP-IDF, so it
// builds and tests on a PC. Feed it every byte from the GPS, in order.
//
// Reads two sentences (any talker: GP, GN, GL, GA, GB):
//   $..RMC  time, date, valid flag, lat/lon, speed, course
//   $..GGA  fix quality, satellites, altitude
// Every sentence ends with *XX, a checksum. Sentences with a wrong checksum are dropped.

#include <cstddef>
#include <cstdint>

namespace brain {
namespace devices {

struct GpsFix {
    bool     valid = false;      // RMC says 'A' (active) and GGA quality > 0
    double   latDeg = 0;         // + north, - south
    double   lonDeg = 0;         // + east,  - west
    float    altitudeM = 0;      // above mean sea level
    float    speedMps = 0;       // over ground
    float    courseDeg = 0;      // direction of travel, 0..360, 0 = north (only meaningful while moving)
    uint8_t  quality = 0;        // 0 none, 1 GPS, 2 DGPS, ...
    uint8_t  satellites = 0;
    uint8_t  hour = 0, minute = 0, second = 0;  // UTC
    uint8_t  day = 0, month = 0;
    uint16_t year = 0;
};

class NmeaParser {
public:
    // Returns true when this byte completed a good RMC or GGA sentence (fix() was updated).
    bool feed(char c);

    const GpsFix& fix() const { return fix_; }
    uint32_t sentencesOk() const { return ok_; }
    uint32_t checksumErrors() const { return badChecksum_; }

private:
    bool finishSentence();
    bool parseRmc(const char* const* f, int n);
    bool parseGga(const char* const* f, int n);

    static constexpr size_t kMaxLen = 96;  // NMEA allows 82 characters
    char     buf_[kMaxLen + 1] = {};
    size_t   len_ = 0;
    bool     inSentence_ = false;
    bool     rmcValid_ = false;
    GpsFix   fix_;
    uint32_t ok_ = 0, badChecksum_ = 0;
};

} // namespace devices
} // namespace brain

#include "NmeaParser.hpp"

#include <cstdlib>
#include <cstring>

namespace brain {
namespace devices {

namespace {

int hexValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// "ddmm.mmmm" (lat) or "dddmm.mmmm" (lon) + hemisphere -> signed decimal degrees
bool parseCoord(const char* value, const char* hemi, double& out) {
    if (!*value || !*hemi) return false;
    const double raw = std::strtod(value, nullptr);
    const int degrees = static_cast<int>(raw / 100);
    double deg = degrees + (raw - degrees * 100) / 60.0;
    if (*hemi == 'S' || *hemi == 'W') deg = -deg;
    out = deg;
    return true;
}

// "hhmmss.ss"
void parseTime(const char* s, GpsFix& fix) {
    if (std::strlen(s) < 6) return;
    fix.hour   = static_cast<uint8_t>((s[0] - '0') * 10 + (s[1] - '0'));
    fix.minute = static_cast<uint8_t>((s[2] - '0') * 10 + (s[3] - '0'));
    fix.second = static_cast<uint8_t>((s[4] - '0') * 10 + (s[5] - '0'));
}

bool isType(const char* field0, const char* type) {
    // field0 is like "GNRMC": skip the 2-letter talker
    return std::strlen(field0) == 5 && std::strcmp(field0 + 2, type) == 0;
}

} // namespace

bool NmeaParser::feed(char c) {
    if (c == '$') {             // a new sentence always starts with '$', even mid-garbage
        inSentence_ = true;
        len_ = 0;
        return false;
    }
    if (!inSentence_) return false;
    if (c == '\r' || c == '\n') {
        inSentence_ = false;
        buf_[len_] = '\0';
        return finishSentence();
    }
    if (len_ >= kMaxLen) {      // too long: not a real sentence
        inSentence_ = false;
        return false;
    }
    buf_[len_++] = c;
    return false;
}

bool NmeaParser::finishSentence() {
    // Checksum: XOR of every character between '$' and '*', written as 2 hex digits after '*'.
    char* star = std::strchr(buf_, '*');
    if (!star || star[1] == '\0' || star[2] == '\0') {
        badChecksum_++;
        return false;
    }
    uint8_t sum = 0;
    for (const char* p = buf_; p < star; p++) sum ^= static_cast<uint8_t>(*p);
    const int hi = hexValue(star[1]), lo = hexValue(star[2]);
    if (hi < 0 || lo < 0 || sum != ((hi << 4) | lo)) {
        badChecksum_++;
        return false;
    }
    *star = '\0';

    // Split on commas in place. Empty fields stay as "" (NMEA leaves fields empty when unknown).
    const char* fields[24];
    int n = 0;
    fields[n++] = buf_;
    for (char* p = buf_; *p && n < 24; p++) {
        if (*p == ',') {
            *p = '\0';
            fields[n++] = p + 1;
        }
    }

    bool used = false;
    if (isType(fields[0], "RMC")) used = parseRmc(fields, n);
    else if (isType(fields[0], "GGA")) used = parseGga(fields, n);
    if (used) {
        ok_++;
        fix_.valid = rmcValid_ && fix_.quality > 0;
    }
    return used;
}

// $GNRMC,hhmmss.ss,A,ddmm.mmmm,N,dddmm.mmmm,E,speedKnots,courseDeg,ddmmyy,...
bool NmeaParser::parseRmc(const char* const* f, int n) {
    if (n < 10) return false;
    parseTime(f[1], fix_);
    rmcValid_ = (f[2][0] == 'A');
    double v;
    if (parseCoord(f[3], f[4], v)) fix_.latDeg = v;
    if (parseCoord(f[5], f[6], v)) fix_.lonDeg = v;
    if (*f[7]) fix_.speedMps = static_cast<float>(std::strtod(f[7], nullptr) * 0.514444);  // knots -> m/s
    if (*f[8]) fix_.courseDeg = static_cast<float>(std::strtod(f[8], nullptr));
    if (std::strlen(f[9]) >= 6) {
        fix_.day   = static_cast<uint8_t>((f[9][0] - '0') * 10 + (f[9][1] - '0'));
        fix_.month = static_cast<uint8_t>((f[9][2] - '0') * 10 + (f[9][3] - '0'));
        fix_.year  = static_cast<uint16_t>(2000 + (f[9][4] - '0') * 10 + (f[9][5] - '0'));
    }
    return true;
}

// $GNGGA,hhmmss.ss,ddmm.mmmm,N,dddmm.mmmm,E,quality,satellites,hdop,altitude,M,...
bool NmeaParser::parseGga(const char* const* f, int n) {
    if (n < 10) return false;
    parseTime(f[1], fix_);
    double v;
    if (parseCoord(f[2], f[3], v)) fix_.latDeg = v;
    if (parseCoord(f[4], f[5], v)) fix_.lonDeg = v;
    fix_.quality    = static_cast<uint8_t>(std::atoi(f[6]));
    fix_.satellites = static_cast<uint8_t>(std::atoi(f[7]));
    if (*f[9]) fix_.altitudeM = static_cast<float>(std::strtod(f[9], nullptr));
    return true;
}

} // namespace devices
} // namespace brain

// Host-side tests for the parts of the Brain library that don't touch hardware.
// From the Brain folder:
//   g++ -std=c++17 -Wall -Wextra -Iinclude/Devices -I../lib/NmeaParser/src test/test_portable.cpp ../lib/NmeaParser/src/NmeaParser.cpp -o test_portable && ./test_portable
#include <cmath>
#include <cstdio>
#include <cstring>

#include "NmeaParser.hpp"
#include "Portable.hpp"

using namespace brain::devices;

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)
#define NEAR(a, b, tol) CHECK(std::fabs((a) - (b)) < (tol))

static bool feedAll(NmeaParser& p, const char* s) {
    bool any = false;
    for (; *s; s++) any |= p.feed(*s);
    return any;
}

static void testBcd() {
    CHECK(bcdToBin(0x59) == 59);
    CHECK(bcdToBin(0x00) == 0);
    CHECK(binToBcd(59) == 0x59);
    CHECK(binToBcd(7) == 0x07);
    for (int i = 0; i < 100; i++) CHECK(bcdToBin(binToBcd(static_cast<uint8_t>(i))) == i);
}

static void testUltrasonic() {
    NEAR(cmFromEchoUs(1166), 20.0f, 0.1f);    // 1166 us -> ~20 cm
    NEAR(cmFromEchoUs(0), 0.0f, 0.001f);
    NEAR(cmFromEchoUs(23324), 400.0f, 1.0f);  // ~4 m, the HC-SR04's max
}

static void testCompassMath() {
    NEAR(mmcCountsToGauss(2048), 1.0f, 1e-6f);
    NEAR(headingDeg(1, 0), 0.0f, 0.01f);
    NEAR(headingDeg(0, 1), 90.0f, 0.01f);
    NEAR(headingDeg(-1, 0), 180.0f, 0.01f);
    NEAR(headingDeg(0, -1), 270.0f, 0.01f);
}

static void testNmeaGood() {
    NmeaParser p;
    // Standard example sentences, checksums valid.
    CHECK(feedAll(p, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n"));
    CHECK(feedAll(p, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n"));
    const GpsFix& f = p.fix();
    CHECK(f.valid);
    NEAR(f.latDeg, 48.1173, 1e-4);            // 48 deg 07.038 min
    NEAR(f.lonDeg, 11.5166667, 1e-4);         // 11 deg 31.000 min
    NEAR(f.altitudeM, 545.4f, 0.01f);
    CHECK(f.satellites == 8);
    CHECK(f.quality == 1);
    NEAR(f.speedMps, 22.4f * 0.514444f, 0.01f);
    NEAR(f.courseDeg, 84.4f, 0.01f);
    CHECK(f.hour == 12 && f.minute == 35 && f.second == 19);
    CHECK(f.day == 23 && f.month == 3 && f.year == 2094);   // "94" -> 2094: the parser assumes 20xx
    CHECK(p.sentencesOk() == 2);
    CHECK(p.checksumErrors() == 0);
}

static void testNmeaRejects() {
    NmeaParser p;
    // One flipped digit: checksum no longer matches.
    CHECK(!feedAll(p, "$GPGGA,123519,4807.038,N,01131.000,E,1,09,0.9,545.4,M,46.9,M,,*47\r\n"));
    CHECK(p.checksumErrors() == 1);
    // No checksum at all.
    CHECK(!feedAll(p, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,\r\n"));
    CHECK(p.checksumErrors() == 2);
    // Garbage, then a good sentence: '$' resyncs.
    CHECK(feedAll(p, "xx\x01\xFF$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n"));
    // Unknown sentence type with a valid checksum: ignored, not an error.
    CHECK(!feedAll(p, "$GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1*39\r\n"));
    CHECK(p.checksumErrors() == 2);
}

static void testNmeaNoFix() {
    NmeaParser p;
    // What a GPS sends before it has a fix: status V, empty fields, quality 0.
    feedAll(p, "$GNRMC,,V,,,,,,,,,,N*4D\r\n");
    feedAll(p, "$GNGGA,,,,,,0,00,99.99,,,,,,*56\r\n");
    CHECK(!p.fix().valid);
    CHECK(p.fix().satellites == 0);
    CHECK(p.checksumErrors() == 0);
}

int main() {
    testBcd();
    testUltrasonic();
    testCompassMath();
    testNmeaGood();
    testNmeaRejects();
    testNmeaNoFix();
    if (failures == 0) printf("all tests passed\n");
    return failures == 0 ? 0 : 1;
}

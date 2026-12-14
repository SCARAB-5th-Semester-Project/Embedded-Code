// Host-side tests (run on a PC, no board needed):
//   g++ -std=c++11 -Wall -Isrc tests/test_sbus.cpp src/SbusFrame.cpp src/SbusParser.cpp src/SbusDecoder.cpp -o test_sbus && ./test_sbus
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "SbusFrame.h"
#include "SbusParser.h"
#include "SbusDecoder.h"

using namespace sbus;

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)
#define NEAR(a, b) CHECK(fabsf((a) - (b)) < 0.01f)

// Two frames captured from the real RX8R (stick idle / SH pressed). Bytes 10-11 are partly
// corrupted in the capture (CH7/CH8 should read 992), CH1..CH3 are fine.
static const uint8_t kIdle[25]    = {0x0F,0xE0,0x23,0x19,0x2B,0xC0,0x07,0x3E,0xF0,0x81,0x03,0x1C,0,0,0,0,0,0,0,0,0,0,0,0,0};
static const uint8_t kPressed[25] = {0x0F,0xE0,0x13,0xD5,0xC4,0xC1,0x07,0x3E,0xF0,0x81,0x07,0x0C,0,0,0,0,0,0,0,0,0,0,0,0,0};
// Looks like a frame at the ends but the flags byte has its top nibble set -> must be rejected.
static const uint8_t kGarbled[25] = {0x0F,0x3C,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0xFC,0x8E,0x0C,0x04,0xA0,0xB9,0x00,0xC0,0x00};

static Frame makeFrame(uint16_t a, uint16_t b, uint16_t c, uint8_t flags = 0) {
  Frame f = {};
  for (int i = 0; i < kChannels; i++) f.ch[i] = kMid;
  f.ch[0] = a; f.ch[1] = b; f.ch[2] = c;
  f.flags = flags;
  return f;
}

static void testRealFrames() {
  Frame f;
  CHECK(unpack(kIdle, f));
  CHECK(f.ch[0] == 992 && f.ch[1] == 804 && f.ch[2] == 172 && f.ch[3] == 992);
  CHECK(unpack(kPressed, f));
  CHECK(f.ch[0] == 992 && f.ch[1] == 674 && f.ch[2] == 1811);
  CHECK(!unpack(kGarbled, f));
}

static void testPackRoundTrip() {
  srand(7);
  for (int n = 0; n < 5000; n++) {
    Frame a = {}, b = {};
    for (int i = 0; i < kChannels; i++) a.ch[i] = rand() & 0x7FF;
    a.flags = rand() & 0x0F;
    uint8_t raw[kFrameSize];
    pack(a, raw);
    CHECK(unpack(raw, b));
    for (int i = 0; i < kChannels; i++) CHECK(a.ch[i] == b.ch[i]);
    CHECK(a.flags == b.flags);
  }
  // all channels centred = the well known idle SBUS frame
  Frame idle = {};
  for (int i = 0; i < kChannels; i++) idle.ch[i] = kMid;
  uint8_t raw[kFrameSize];
  pack(idle, raw);
  static const uint8_t want[25] = {0x0F,0xE0,0x03,0x1F,0xF8,0xC0,0x07,0x3E,0xF0,0x81,0x0F,0x7C,
                                   0xE0,0x03,0x1F,0xF8,0xC0,0x07,0x3E,0xF0,0x81,0x0F,0x7C,0x00,0x00};
  CHECK(memcmp(raw, want, 25) == 0);
}

// every frame the parser emits must be one of the genuine ones we fed in
static bool isGenuine(const Frame &f) {
  return f.ch[0] == 992 && ((f.ch[1] == 804 && f.ch[2] == 172) || (f.ch[1] == 674 && f.ch[2] == 1811));
}

static void testParserResync() {
  const uint8_t junk[] = {0x55, 0x0F, 0x01, 0xAA, 0x00, 0x0F, 0x0F};   // includes fake start bytes
  struct Chunk { const uint8_t *p; size_t n; };

  // 1) junk, then good frames. The fake start bytes at the end of the junk plus the zero padding
  //    of the first frame look like a frame (this used to be accepted as a real one). Now the
  //    parser needs a second aligned frame to confirm, so only genuine frames come out.
  {
    Parser p; int got = 0, fake = 0;
    Chunk c[] = {{junk, sizeof(junk)}, {kIdle, 25}, {kPressed, 25}, {kIdle, 25}, {kPressed, 25}, {kIdle, 25}};
    for (size_t s = 0; s < 6; s++)
      for (size_t i = 0; i < c[s].n; i++)
        if (p.feed(c[s].p[i])) { got++; if (!isGenuine(p.frame())) fake++; }
    CHECK(fake == 0);
    CHECK(got >= 3);
    CHECK(p.locked());
  }

  // 2) a garbled frame in the middle drops the lock and is never output; the parser recovers
  {
    Parser p; int got = 0, fake = 0;
    Chunk c[] = {{junk, sizeof(junk)}, {kIdle, 25}, {kPressed, 25}, {kIdle, 25}, {kGarbled, 25},
                 {kIdle, 25}, {kPressed, 25}, {kIdle, 25}, {kPressed, 25}};
    for (size_t s = 0; s < 9; s++)
      for (size_t i = 0; i < c[s].n; i++)
        if (p.feed(c[s].p[i])) { got++; if (!isGenuine(p.frame())) fake++; }
    CHECK(fake == 0);
    CHECK(got >= 4);
    CHECK(p.locked());
  }
}

static void testDecoderBasics() {
  DecoderConfig cfg;
  Decoder d(cfg);
  uint32_t t = 1000;
  CHECK(!d.connected(t));

  for (int i = 0; i < 5; i++, t += 18) CHECK(d.push(makeFrame(992, 992, kMin), t));
  CHECK(d.connected(t));
  NEAR(d.axis(1), 0.0f);
  CHECK(!d.on(3));

  // full right / full left
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(kMax, kMin, kMax), t);
  NEAR(d.axis(1), 1.0f);
  NEAR(d.axis(2), -1.0f);
  CHECK(d.on(3));

  // deadband: 3% from centre reads 0, 50% reads ~0.47
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992 + 25, 992 + 410, kMin), t);
  NEAR(d.axis(1), 0.0f);
  NEAR(d.axis(2), (0.50f - 0.05f) / 0.95f);

  // timeout
  CHECK(d.connected(t));
  CHECK(!d.connected(t + 1000));
}

static void testRejectsAndSpikes() {
  Decoder d;
  uint32_t t = 0;
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992, 992, kMin), t);

  CHECK(!d.push(makeFrame(992, 992, kMin, kFlagFailsafe), t));      // failsafe flag
  CHECK(!d.push(makeFrame(992, 992, kMin, kFlagFrameLost), t));     // lost frame flag
  CHECK(!d.push(makeFrame(2047, 992, kMin), t));                    // out of range
  CHECK(d.framesRejected() == 3);

  // a single-frame spike is removed by the median of 3
  d.push(makeFrame(1800, 992, kMin), t += 18);
  NEAR(d.axis(1), 0.0f);
  d.push(makeFrame(992, 992, kMin), t += 18);
  NEAR(d.axis(1), 0.0f);
}

static void testSwitches() {
  Decoder d;
  uint32_t t = 0;
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992, 992, kMin), t);
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992, 992, 1200), t);   // between the thresholds
  CHECK(!d.on(3));                                                             // hysteresis: still off
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992, 992, kMax), t);
  CHECK(d.on(3));
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992, 992, 1200), t);
  CHECK(d.on(3));                                                              // still on
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992, 992, kMin), t);
  CHECK(!d.on(3));

  CHECK(d.position3(3) == 0);
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992, 992, 992), t);
  CHECK(d.position3(3) == 1);
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(992, 992, kMax), t);
  CHECK(d.position3(3) == 2);
}

static void testCalibration() {
  Decoder d;
  uint32_t t = 0;
  d.startCalibration(0x0001, 10);                       // CH1 only
  CHECK(d.calibrating());
  for (int i = 0; i < 12; i++, t += 18) d.push(makeFrame(1031, 992, kMin), t);
  CHECK(!d.calibrating());
  CHECK(d.centre(1) == 1031);
  CHECK(d.centre(2) == 992);
  NEAR(d.axisRaw(1), 0.0f);                             // the stick's resting point is now the centre
  for (int i = 0; i < 5; i++, t += 18) d.push(makeFrame(kMax, 992, kMin), t);
  NEAR(d.axisRaw(1), 1.0f);                             // and the end still reaches +1
}

static void testBounds() {
  Decoder d;
  CHECK(d.raw(0) == kMid && d.raw(17) == kMid);
  NEAR(d.axis(0), 0.0f);
  CHECK(!d.on(99));
}

int main() {
  testRealFrames();
  testPackRoundTrip();
  testParserResync();
  testDecoderBasics();
  testRejectsAndSpikes();
  testSwitches();
  testCalibration();
  testBounds();
  if (failures == 0) printf("all tests passed\n");
  else printf("%d check(s) failed\n", failures);
  return failures ? 1 : 0;
}

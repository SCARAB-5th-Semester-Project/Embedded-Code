// Host-side tests (run on a PC, no board needed):
//   g++ -std=c++17 -Wall -Isrc tests/test_drivelink.cpp src/LinkFrame.cpp src/Mixer.cpp src/CommandWatch.cpp -o test_drivelink && ./test_drivelink
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "CommandWatch.h"
#include "LinkFrame.h"
#include "Mixer.h"

using namespace drivelink;

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)
#define NEAR(a, b) CHECK(fabsf((a) - (b)) < 0.01f)

static Frame cmd(int16_t l, int16_t r, bool armed, uint8_t counter) {
  Command c; c.left = l; c.right = r; c.armed = armed; c.counter = counter;
  return encode(c);
}

int main() {
  // ---- encode / decode ----
  {
    Frame f = cmd(-1000, 733, true, 200);
    CHECK(f.id == 0x100 && f.len == 6);
    CHECK(f.data[0] == 0x18 && f.data[1] == 0xFC);          // -1000 = 0xFC18 little endian
    Command c;
    CHECK(decode(f, c));
    CHECK(c.left == -1000 && c.right == 733 && c.armed && c.counter == 200);
    DriveState wrong; CHECK(!decode(f, wrong));              // a command is not a drive state
    DriveState st; st.left = 5; st.right = -6; st.faults = 3; st.counter = 9;
    DriveState back; CHECK(decode(encode(st), back));
    CHECK(back.left == 5 && back.right == -6 && back.faults == 3 && back.counter == 9);
  }
  // ---- wire format + CRC ----
  {
    Frame f = cmd(100, -100, true, 7);
    uint8_t w[kMaxWire];
    const size_t n = packWire(f, w);
    CHECK(n == 10);
    Frame g;
    CHECK(unpackWire(w, n, g));
    CHECK(g.id == f.id && g.len == f.len && memcmp(g.data, f.data, f.len) == 0);
    w[5] ^= 0x10;                                           // one flipped bit
    CHECK(!unpackWire(w, n, g));
    w[5] ^= 0x10;
    CHECK(!unpackWire(w, n - 1, g));                        // truncated
    CHECK(!unpackWire(w, 3, g));
    uint8_t lie[kMaxWire]; memcpy(lie, w, n); lie[2] = 9;   // claims more data than allowed
    CHECK(!unpackWire(lie, n, g));
    // known CRC-8 (poly 0x07) check value: "123456789" -> 0xF4
    const uint8_t digits[] = {'1','2','3','4','5','6','7','8','9'};
    CHECK(crc8(digits, 9) == 0xF4);
  }
  // ---- mixer ----
  {
    Tracks t = mix(0.5f, 0.0f);   NEAR(t.left, 0.5f);  NEAR(t.right, 0.5f);
    t = mix(0.0f, 1.0f);          NEAR(t.left, -1.0f); NEAR(t.right, 1.0f);    // spin left
    t = mix(1.0f, 0.5f);          NEAR(t.left, 0.333f); NEAR(t.right, 1.0f);   // scaled, ratio kept
    t = mix(-0.4f, 0.0f);         NEAR(t.left, -0.4f); NEAR(t.right, -0.4f);
    MixConfig inv; inv.invertThrottle = true; inv.invertTurn = true;
    t = mix(0.5f, 0.0f, inv);     NEAR(t.left, -0.5f); NEAR(t.right, -0.5f);
    t = mix(0.0f, 0.5f, inv);     NEAR(t.left, 0.5f);  NEAR(t.right, -0.5f);
    MixConfig soft; soft.turnGain = 0.5f;
    t = mix(0.0f, 1.0f, soft);    NEAR(t.left, -0.5f); NEAR(t.right, 0.5f);
    t = mix(5.0f, 0.0f);          NEAR(t.left, 1.0f);                           // out-of-range input is clamped
    CHECK(toWire(1.0f) == 1000 && toWire(-1.0f) == -1000 && toWire(0.0f) == 0);
    CHECK(toWire(2.0f) == 1000 && toWire(-0.5f) == -500);
  }
  // ---- watchdog ----
  {
    CommandWatch w(100);
    CHECK(w.current(0).reason == Reason::NeverReceived);
    CHECK(w.feed(cmd(300, 400, true, 10), 1000));
    Output o = w.current(1050);
    CHECK(o.drive() && o.left == 300 && o.right == 400);
    CHECK(w.current(1100).drive());                         // exactly at the limit: still fine
    o = w.current(1101);
    CHECK(o.reason == Reason::TimedOut && o.left == 0 && o.right == 0);
    CHECK(!w.feed(cmd(999, 999, true, 10), 1102));          // repeat of the same counter
    CHECK(!w.feed(cmd(999, 999, true, 9), 1103));           // older one
    CHECK(w.ignored() == 2);
    CHECK(w.current(1104).reason == Reason::TimedOut);      // ignored frames do not revive it
    CHECK(w.feed(cmd(50, 60, true, 13), 1110));             // 11 and 12 never came
    CHECK(w.missed() == 2 && w.current(1111).left == 50);
    CHECK(w.feed(cmd(0, 0, false, 14), 1120));
    CHECK(w.current(1121).reason == Reason::NotArmed);      // not armed -> zeros even though fresh
    // counter wrap-around 255 -> 0 is a normal step
    CommandWatch x(100);
    CHECK(x.feed(cmd(1, 1, true, 255), 0));
    CHECK(x.feed(cmd(2, 2, true, 0), 20) && x.missed() == 0);
    // a frame of the wrong kind is ignored
    DriveState ds; CHECK(!x.feed(encode(ds), 30));
    CHECK(x.ignored() == 1);
  }
  printf(failures ? "%d FAILED\n" : "all tests passed\n", failures);
  return failures ? 1 : 0;
}

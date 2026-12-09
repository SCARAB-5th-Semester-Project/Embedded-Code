#include "Mixer.h"

#include <math.h>

namespace drivelink {

static float clamp1(float x) { return x > 1.0f ? 1.0f : (x < -1.0f ? -1.0f : x); }

Tracks mix(float v, float w, const MixConfig &cfg) {
  v = clamp1(cfg.invertThrottle ? -v : v);
  w = clamp1(cfg.invertTurn ? -w : w) * cfg.turnGain;

  float l = v - w;
  float r = v + w;
  const float big = fmaxf(fabsf(l), fabsf(r));
  if (big > 1.0f) {
    l /= big;
    r /= big;
  }
  Tracks t;
  t.left = l;
  t.right = r;
  return t;
}

int16_t toWire(float x) {
  return static_cast<int16_t>(lroundf(clamp1(x) * 1000.0f));
}

}  // namespace drivelink

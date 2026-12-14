#include "SbusDecoder.h"

namespace sbus {

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) b = c;
  return (a > b) ? a : b;
}

Decoder::Decoder(const DecoderConfig &cfg) : cfg_(cfg) {
  for (int i = 0; i < kChannels; i++) {
    hist_[i][0] = hist_[i][1] = hist_[i][2] = kMid;
    med_[i] = kMid;
    centre_[i] = kMid;
    calSum_[i] = 0;
  }
}

bool Decoder::push(const Frame &f, uint32_t nowMs) {
  if (f.failsafe() || f.frameLost()) { rejected_++; return false; }

  for (int i = 0; i < kChannels; i++) {
    if ((cfg_.validateMask >> i) & 1) {
      if (f.ch[i] + 20 < kMin || f.ch[i] > kMax + 40) { rejected_++; return false; }
    }
  }

  for (int i = 0; i < kChannels; i++) {
    hist_[i][2] = hist_[i][1];
    hist_[i][1] = hist_[i][0];
    hist_[i][0] = f.ch[i];
  }
  if (histCount_ < 3) histCount_++;

  for (int i = 0; i < kChannels; i++) {
    med_[i] = (histCount_ < 3) ? f.ch[i] : median3(hist_[i][0], hist_[i][1], hist_[i][2]);
    if (med_[i] > cfg_.switchOn)  onMask_ |= (uint16_t)(1u << i);
    if (med_[i] < cfg_.switchOff) onMask_ &= (uint16_t)~(1u << i);
  }

  if (calFrames_) {
    for (int i = 0; i < kChannels; i++) if ((calMask_ >> i) & 1) calSum_[i] += med_[i];
    if (++calN_ >= calFrames_) {
      for (int i = 0; i < kChannels; i++)
        if ((calMask_ >> i) & 1) centre_[i] = (uint16_t)(calSum_[i] / calN_);
      calFrames_ = 0;
    }
  }

  everGood_ = true;
  lastGoodMs_ = nowMs;
  accepted_++;
  return true;
}

bool Decoder::connected(uint32_t nowMs) const {
  return everGood_ && (uint32_t)(nowMs - lastGoodMs_) <= cfg_.timeoutMs;
}

uint16_t Decoder::raw(int ch) const { return validCh(ch) ? med_[ch - 1] : kMid; }

uint16_t Decoder::centre(int ch) const { return validCh(ch) ? centre_[ch - 1] : kMid; }

float Decoder::axisRaw(int ch) const {
  if (!validCh(ch)) return 0.0f;
  int c = centre_[ch - 1];
  int v = med_[ch - 1];
  float n = (v >= c) ? (float)(v - c) / (float)(kMax - c)
                     : (float)(v - c) / (float)(c - kMin);   // each side scaled separately
  if (n > 1.0f) n = 1.0f;
  if (n < -1.0f) n = -1.0f;
  return n;
}

float Decoder::axis(int ch) const {
  float n = axisRaw(ch);
  float a = n < 0 ? -n : n;
  if (a < cfg_.deadband) return 0.0f;
  a = (a - cfg_.deadband) / (1.0f - cfg_.deadband);
  return n < 0 ? -a : a;
}

bool Decoder::on(int ch) const { return validCh(ch) && ((onMask_ >> (ch - 1)) & 1); }

int Decoder::position3(int ch) const {
  if (!validCh(ch)) return 1;
  uint16_t v = med_[ch - 1];
  if (v < (kMin + kMid) / 2) return 0;
  if (v > (kMid + kMax) / 2) return 2;
  return 1;
}

void Decoder::startCalibration(uint16_t chMask, uint16_t frames) {
  calMask_ = chMask;
  calFrames_ = frames;
  calN_ = 0;
  for (int i = 0; i < kChannels; i++) calSum_[i] = 0;
}

}  // namespace sbus

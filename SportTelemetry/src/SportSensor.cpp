#ifdef ESP_PLATFORM
#include "SportSensor.h"

#include <esp_attr.h>
#include <esp_cpu.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <soc/gpio_reg.h>
#include <soc/gpio_sig_map.h>
#include <soc/soc.h>
#include <soc/soc_caps.h>

namespace sport {

namespace {

constexpr uint32_t kBaud = 57600;
constexpr uint32_t kWaitForPollUs = 15000;  // polls come every ~12 ms

inline uint32_t cycles() { return esp_cpu_get_cycle_count(); }

class Critical {  // interrupts off on this core while alive
 public:
  explicit Critical(portMUX_TYPE *m) : m_(m) { portENTER_CRITICAL(m_); }
  ~Critical() { portEXIT_CRITICAL(m_); }
 private:
  portMUX_TYPE *m_;
};

}  // namespace

// ---------------- helpers (all inline, no flash calls in the timing-critical part) ----------------
#define SPORT_INLINE static inline __attribute__((always_inline))

SPORT_INLINE uint32_t halfBitsToCc(uint32_t halfBits, uint32_t cps) {
  return static_cast<uint32_t>((static_cast<uint64_t>(halfBits) * cps) / (2ULL * kBaud));
}
SPORT_INLINE uint32_t usToCc(uint32_t us, uint32_t cps) {
  return static_cast<uint32_t>((static_cast<uint64_t>(us) * cps) / 1000000ULL);
}
SPORT_INLINE void waitUntil(uint32_t t) {
  while (static_cast<int32_t>(cycles() - t) < 0) {
  }
}
SPORT_INLINE int readPin(uint32_t pin) {
#if SOC_GPIO_PIN_COUNT > 32
  if (pin >= 32) return (REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1;
#endif
  return (REG_READ(GPIO_IN_REG) >> pin) & 1;
}
SPORT_INLINE void writePin(uint32_t pin, int level) {
#if SOC_GPIO_PIN_COUNT > 32
  if (pin >= 32) {
    REG_WRITE(level ? GPIO_OUT1_W1TS_REG : GPIO_OUT1_W1TC_REG, 1UL << (pin - 32));
    return;
  }
#endif
  REG_WRITE(level ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1UL << pin);
}

// Byte whose start bit (physical rise, the line is inverted) was seen at tStart. Samples mid-bit.
SPORT_INLINE uint8_t decodeByte(uint32_t pin, uint32_t tStart, uint32_t cps) {
  uint8_t v = 0;
  for (int k = 1; k <= 8; k++) {
    waitUntil(tStart + halfBitsToCc(2 * k + 1, cps));
    v |= static_cast<uint8_t>(!readPin(pin)) << (k - 1);
  }
  return v;
}

// Sends n bytes, start bit at t0: inverted 57600 8N1 (start = high, a 1-bit = low, stop = low).
// Reads the wire back in the middle of each bit. Returns the number of bits that did not match.
SPORT_INLINE uint32_t sendBits(uint32_t pin, const uint8_t *d, int n, uint32_t t0, uint32_t cps) {
  uint32_t bad = 0, idx = 0;
  for (int i = 0; i < n; i++) {
    for (int bit = 0; bit < 10; bit++, idx++) {
      const int logical = (bit == 0) ? 0 : (bit == 9) ? 1 : ((d[i] >> (bit - 1)) & 1);
      const int phys = !logical;
      waitUntil(t0 + halfBitsToCc(2 * idx, cps));
      writePin(pin, phys);
      waitUntil(t0 + halfBitsToCc(2 * idx + 1, cps));
      if (readPin(pin) != phys) bad++;
    }
  }
  waitUntil(t0 + halfBitsToCc(2 * idx, cps));
  writePin(pin, 0);  // back to idle (low)
  return bad;
}

// ---------------- public API ----------------
esp_err_t Sensor::begin(gpio_num_t pin, int physicalId, uint16_t replyDelayUs) {
  if (pin == GPIO_NUM_NC || !GPIO_IS_VALID_OUTPUT_GPIO(pin)) return ESP_ERR_INVALID_ARG;
  const uint8_t id = pollId(physicalId);
  if (id == 0xFF) return ESP_ERR_INVALID_ARG;

  // How fast does the cycle counter really run? Measure it against the system timer.
  const uint32_t c0 = cycles();
  const int64_t u0 = esp_timer_get_time();
  while (esp_timer_get_time() - u0 < 20000) {
  }
  const uint32_t c1 = cycles();
  const int64_t u1 = esp_timer_get_time();
  cyclesPerSec_ = static_cast<uint32_t>(static_cast<uint64_t>(c1 - c0) * 1000000ULL / static_cast<uint64_t>(u1 - u0));

  pin_ = pin;
  pollId_ = id;
  replyDelayUs_ = replyDelayUs;

  esp_err_t e = gpio_reset_pin(pin);
  if (e == ESP_OK) e = gpio_set_direction(pin, GPIO_MODE_INPUT);
  if (e == ESP_OK) e = gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);  // the line idles low
  return e;
}

int Sensor::addSlot(uint16_t appId) {
  if (nSlots_ >= kMaxSlots) return -1;
  slots_[nSlots_].appId = appId;
  return nSlots_++;
}

void Sensor::set(int slot, uint32_t value) {
  if (slot < 0 || slot >= nSlots_) return;
  slots_[slot].value.store(value, std::memory_order_relaxed);
  slots_[slot].valid.store(true, std::memory_order_release);
}

bool Sensor::linked() const {
  const int64_t last = lastOurPollUs_.load();
  return last != 0 && (esp_timer_get_time() - last) < 100000;
}

Stats Sensor::stats() const { return Stats{polls_.load(), answered_.load(), undecodable_.load(), badBits_.load()}; }

Diag Sensor::diag() const {
  Diag d{};
  for (int i = 0; i < 32; i++) d.idCount[i] = idCount_[i].load(std::memory_order_relaxed);
  d.lastPollByte = lastPollByte_.load(std::memory_order_relaxed);
  d.seq = replySeq_.load(std::memory_order_acquire);
  d.lastReplyLen = lastReplyLen_.load(std::memory_order_relaxed);
  for (int i = 0; i < kMaxFrameBytes; i++) d.lastReply[i] = lastReply_[i];
  return d;
}

// Round robin over the slots that have a value. Nothing to report yet: the empty frame.
int Sensor::nextFrame(uint8_t *out) {
  for (int i = 0; i < nSlots_; i++) {
    const int s = (next_ + i) % nSlots_;
    if (slots_[s].valid.load(std::memory_order_acquire)) {
      next_ = (s + 1) % nSlots_;
      return buildFrame(slots_[s].appId, slots_[s].value.load(std::memory_order_relaxed), out);
    }
  }
  return buildEmptyFrame(out);
}

void IRAM_ATTR Sensor::service() {
  if (pin_ == GPIO_NUM_NC) return;
  // Prepare the reply first, so it is ready the moment our ID comes by. It stays prepared
  // until we actually send it (polls of other IDs must not use it up).
  if (frameLen_ == 0) frameLen_ = nextFrame(frame_);

  const uint32_t pin = static_cast<uint32_t>(pin_);
  const uint32_t cps = cyclesPerSec_;

  // Wait for the line to be idle (low), then for the start bit of the 0x7E marker (a rising edge).
  const uint32_t tWait = cycles();
  const uint32_t timeout = usToCc(kWaitForPollUs, cps);
  while (readPin(pin)) {
    if (cycles() - tWait > timeout) return;
  }
  while (!readPin(pin)) {
    if (cycles() - tWait > timeout) return;
  }
  const uint32_t tMarker = cycles();

  bool ours = false;
  bool decoded = false;
  bool marker = false;
  uint32_t bad = 0;
  uint8_t seenId = 0;
  uint8_t sent[kMaxFrameBytes];   // copy of the reply, so it can be shown after the critical section
  int sentLen = 0;
  {
    Critical cs(&mux_);
    if (decodeByte(pin, tMarker, cps) == kPollMarker) {
      marker = true;
      waitUntil(tMarker + halfBitsToCc(2 * 9 + 1, cps));  // middle of the stop bit: the line is low
      const uint32_t tWindow = cycles();
      uint32_t tId = 0;
      bool gotId = false;
      while (cycles() - tWindow < halfBitsToCc(2 * 8, cps)) {  // the ID byte's start bit follows right away
        if (readPin(pin)) {
          tId = cycles();
          gotId = true;
          break;
        }
      }
      if (gotId) {
        const uint8_t id = decodeByte(pin, tId, cps);
        decoded = true;
        seenId = id;
        if (id == pollId_) {
          ours = true;
          const uint32_t pollEnd = tId + halfBitsToCc(2 * 10, cps);  // end of the ID byte's stop bit
          const uint32_t start = pollEnd + usToCc(replyDelayUs_, cps);
          // switch the pin to "drive": plain GPIO output, idle low (the line is low already: no glitch)
          gpio_set_level(pin_, 0);
          esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
          gpio_set_direction(pin_, GPIO_MODE_INPUT_OUTPUT);
          waitUntil(start - usToCc(2, cps));
          sentLen = frameLen_;
          for (int i = 0; i < sentLen; i++) sent[i] = frame_[i];
          bad = sendBits(pin, frame_, frameLen_, start, cps);
          gpio_set_direction(pin_, GPIO_MODE_INPUT);  // let go of the wire
        }
      }
    }
  }

  if (!marker || !decoded) {
    undecodable_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  polls_.fetch_add(1, std::memory_order_relaxed);
  lastPollByte_.store(seenId, std::memory_order_relaxed);
  idCount_[seenId & 0x1F].fetch_add(1, std::memory_order_relaxed);   // low 5 bits = physical ID 0..31
  if (ours) {
    for (int i = 0; i < sentLen; i++) lastReply_[i] = sent[i];
    lastReplyLen_.store(sentLen, std::memory_order_relaxed);
    replySeq_.fetch_add(1, std::memory_order_release);
    answered_.fetch_add(1, std::memory_order_relaxed);
    badBits_.fetch_add(bad, std::memory_order_relaxed);
    lastOurPollUs_.store(esp_timer_get_time());
    frameLen_ = 0;  // sent: prepare the next one on the next call
  }
}

}  // namespace sport
#endif  // ESP_PLATFORM

// SportSensor.h - ESP-IDF glue: answers the receiver's S.Port polls on ONE wire, so the radio
// shows our values as sensors. Only compiled on ESP-IDF builds (ESP_PLATFORM), so PC tests skip it.
//
//   static sport::Sensor tm;
//   tm.begin(GPIO_NUM_x, 13);                                   // physical ID 13 (poll byte 0x0D)
//   int temp = tm.addSlot(sport::appid::Temp1);                 // one slot per value to send
//   ...from any task:         tm.set(temp, 1234);
//   ...in its OWN task:       for (;;) tm.service();            // blocks until the next poll (<= ~15 ms)
//
// Why bit-banging: the single-wire inverted 57600 baud line has to switch from "listening" to
// "talking" within ~40 us of the end of the poll. The UART peripheral cannot be switched that
// fast, so the reply is timed with the CPU cycle counter and the GPIO registers directly.
// The wire is read back in the middle of every bit we send, and mismatches are counted.
//
// Timing rules (keep them or the radio will not see us):
//  - service() disables interrupts on its core for about 2.5 ms per answered poll.
//    Run it in a task pinned to its own core, with nothing time-critical on that core.
//  - service() busy-waits on purpose and never yields. On a core whose idle task is watched
//    (core 0 by default) that trips the task watchdog; use the other core.
#pragma once
#ifdef ESP_PLATFORM
#include <atomic>
#include <cstdint>

#include <driver/gpio.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>

#include "SportFrame.h"

namespace sport {

struct Stats {
  uint32_t polls;        // polls decoded (any physical ID)
  uint32_t answered;     // polls of our ID that we answered
  uint32_t undecodable;  // 0x7E seen but no valid poll after it
  uint32_t badWireBits;  // bits where the wire did not show the level we drove (should stay 0)
};

// What one service() call did
enum class Poll : uint8_t {
  None,         // no poll within ~15 ms: receiver off or not wired
  Undecodable,  // something on the wire, but not a valid poll
  Other,        // a poll for another sensor
  Answered,     // our poll, answered
};

class Sensor {
 public:
  static constexpr int kMaxSlots = 16;

  Sensor() = default;
  Sensor(const Sensor &) = delete;
  Sensor &operator=(const Sensor &) = delete;

  // pin: the S.Port wire, a real GPIO number (not a board label). physicalId: 0..27, our sensor ID
  // (13 and 2 are free of real FrSky sensors we own; any unused one works).
  // replyDelayUs: gap between the end of the poll and our start bit. 40 works on an RX8R-Pro.
  esp_err_t begin(gpio_num_t pin, int physicalId, uint16_t replyDelayUs = 40);

  // Change the gap later, for a receiver that asks for us but doesn't accept the answers
  void setReplyDelay(uint16_t us) { replyDelayUs_.store(us); }
  uint16_t replyDelay() const { return replyDelayUs_.load(); }

  // Register a value to send. Call before service() starts. Returns the slot, or -1 if full.
  int addSlot(uint16_t appId);

  // Set the value of a slot. Safe from any task, any time. Slots never set are skipped.
  // Until at least one slot has a value we answer with the "nothing to report" frame.
  void set(int slot, uint32_t value);

  // Stop sending a slot until the next set(), for when the value is no longer known. The radio then
  // shows the sensor as lost instead of an old number.
  void clear(int slot);

  // Waits for the next poll and answers it if it is ours. Call it in a loop from its own task.
  // Returns after the poll was handled, or after ~15 ms if there was no poll (receiver off).
  // It never sleeps by itself. To share the core, sleep between calls based on the result: the next
  // poll is ~12 ms after the previous one (see src/Telemetry.cpp).
  Poll service();

  // True if the receiver polled our ID in the last 100 ms, i.e. it has accepted us as a sensor
  // (an unknown ID is only polled about every 336 ms).
  bool linked() const;

  Stats stats() const;

 private:
  struct Slot {
    uint16_t appId = 0;
    std::atomic<uint32_t> value{0};
    std::atomic<bool> valid{false};
  };

  int prepareFrame(uint8_t *out);

  gpio_num_t pin_ = GPIO_NUM_NC;
  uint8_t pollId_ = 0;
  std::atomic<uint16_t> replyDelayUs_{40};
  uint32_t cyclesPerSec_ = 240000000UL;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

  Slot slots_[kMaxSlots];
  int nSlots_ = 0;
  int next_ = 0;         // first slot to try for the next reply
  int preparedSlot_ = -1; // slot in frame_, -1 = the empty frame

  uint8_t frame_[kMaxFrameBytes];  // the reply prepared for the next poll of our ID
  int frameLen_ = 0;

  std::atomic<uint32_t> polls_{0}, answered_{0}, undecodable_{0}, badBits_{0};
  std::atomic<int64_t> lastOurPollUs_{0};
};

}  // namespace sport
#endif  // ESP_PLATFORM

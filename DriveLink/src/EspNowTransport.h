// EspNowTransport.h - sends and receives drivelink frames over ESP-NOW (Wi-Fi radio, no router).
// Used for testing now, while CAN is not ready. Only compiled on ESP-IDF builds.
//
//   static drivelink::EspNowTransport link;
//   link.begin();                          // Wi-Fi on channel 1, broadcast to every ESP-NOW listener
//   link.send(drivelink::encode(cmd));
//   drivelink::Frame f;  while (link.receive(f)) { ... }
//
// Broadcast = no ACK and no retries, on purpose: at 50 Hz the next packet beats a retry
// (SCARAB_Design_Notes.md section 6). Give begin() a MAC to send to one board only.
//
// The Wi-Fi tasks run on core 0. Keep it that way: the S.Port answers (SportSensor) disable
// interrupts on core 1 for ~2.5 ms and must not share a core with the radio.
#pragma once
#ifdef ESP_PLATFORM
#include <stdint.h>

#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "Transport.h"

namespace drivelink {

struct LinkStats {
  uint32_t sent = 0;
  uint32_t sendFailed = 0;    // esp_now_send refused the packet
  uint32_t received = 0;      // good frames queued for receive()
  uint32_t bad = 0;           // packets that failed the length / CRC check
  uint32_t dropped = 0;       // good frames lost because the receive queue was full
};

class EspNowTransport : public Transport {
 public:
  // peerMac = nullptr -> broadcast. channel: 1..13, every board must use the same one.
  esp_err_t begin(const uint8_t *peerMac = nullptr, uint8_t channel = 1);

  bool send(const Frame &f) override;
  bool receive(Frame &out) override;

  const LinkStats &stats() const { return stats_; }
  bool up() const { return queue_ != nullptr; }

 private:
  void handle(const uint8_t *data, int len);   // called from the Wi-Fi task
  friend struct EspNowAccess;

  QueueHandle_t queue_ = nullptr;
  uint8_t peer_[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  LinkStats stats_;
};

}  // namespace drivelink
#endif  // ESP_PLATFORM

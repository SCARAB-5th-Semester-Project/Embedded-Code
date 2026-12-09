#ifdef ESP_PLATFORM
#include "EspNowTransport.h"

#include <string.h>

#include <esp_event.h>
#include <esp_netif.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <nvs_flash.h>

namespace drivelink {

struct EspNowAccess {
  static void deliver(EspNowTransport *t, const uint8_t *data, int len) { t->handle(data, len); }
};

namespace {
EspNowTransport *g_self = nullptr;   // the receive callback has no user pointer

void recvCallback(const esp_now_recv_info_t *, const uint8_t *data, int len) {
  if (g_self) EspNowAccess::deliver(g_self, data, len);
}
}  // namespace

esp_err_t EspNowTransport::begin(const uint8_t *peerMac, uint8_t channel) {
  if (queue_) return ESP_OK;
  if (peerMac) memcpy(peer_, peerMac, 6);

  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    e = nvs_flash_init();
  }
  if (e != ESP_OK) return e;

  e = esp_netif_init();
  if (e != ESP_OK) return e;
  e = esp_event_loop_create_default();
  if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return e;   // already created is fine

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  if ((e = esp_wifi_init(&cfg)) != ESP_OK) return e;
  esp_wifi_set_storage(WIFI_STORAGE_RAM);
  if ((e = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK) return e;
  if ((e = esp_wifi_start()) != ESP_OK) return e;
  esp_wifi_set_ps(WIFI_PS_NONE);                              // no power save: lowest latency
  if ((e = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE)) != ESP_OK) return e;

  if ((e = esp_now_init()) != ESP_OK) return e;

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, peer_, 6);
  peer.channel = 0;                                           // 0 = the current channel
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if ((e = esp_now_add_peer(&peer)) != ESP_OK) return e;

  QueueHandle_t q = xQueueCreate(16, sizeof(Frame));
  if (!q) return ESP_ERR_NO_MEM;
  g_self = this;
  if ((e = esp_now_register_recv_cb(&recvCallback)) != ESP_OK) {
    vQueueDelete(q);
    g_self = nullptr;
    return e;
  }
  queue_ = q;
  return ESP_OK;
}

bool EspNowTransport::send(const Frame &f) {
  if (!queue_) return false;
  uint8_t wire[kMaxWire];
  const size_t n = packWire(f, wire);
  if (esp_now_send(peer_, wire, n) != ESP_OK) {
    stats_.sendFailed++;
    return false;
  }
  stats_.sent++;
  return true;
}

bool EspNowTransport::receive(Frame &out) {
  return queue_ && xQueueReceive(queue_, &out, 0) == pdTRUE;
}

// Runs in the Wi-Fi task. Keep it short: check, queue, return.
void EspNowTransport::handle(const uint8_t *data, int len) {
  if (!queue_ || len <= 0) return;
  Frame f;
  if (!unpackWire(data, static_cast<size_t>(len), f)) {
    stats_.bad++;
    return;
  }
  if (xQueueSend(queue_, &f, 0) != pdTRUE) {
    stats_.dropped++;
    return;
  }
  stats_.received++;
}

}  // namespace drivelink
#endif  // ESP_PLATFORM

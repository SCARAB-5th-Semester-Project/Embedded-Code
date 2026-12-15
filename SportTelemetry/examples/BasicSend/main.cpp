// BasicSend - show a number on the Taranis as sensor "Tmp1" (RX8R-Pro Smart Port wire -> one GPIO).
// Wiring: Smart Port signal -> S_PORT pin, common GND. In the radio: Telemetry page -> Discover new sensors.
// Use a real GPIO number for the pin, not a board label.
#include <cstdio>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "SportSensor.h"

static constexpr gpio_num_t S_PORT = GPIO_NUM_NC;  // TODO: set to the real pin

static sport::Sensor tm;

static void sportTask(void *) {
  for (;;) tm.service();  // blocks until the next poll, never yields (see SportSensor.h)
}

extern "C" void app_main() {
  esp_err_t e = tm.begin(S_PORT, 13);  // physical ID 13 = poll byte 0x0D
  if (e != ESP_OK) {
    printf("S.Port init failed: %s\n", esp_err_to_name(e));
    return;
  }
  const int temp = tm.addSlot(sport::appid::Temp1);
  xTaskCreatePinnedToCore(sportTask, "sport", 4096, nullptr, 5, nullptr, 1);  // own core

  uint32_t counter = 0;
  for (;;) {
    tm.set(temp, counter++);  // any task, any time
    const sport::Stats s = tm.stats();
    printf("linked %d | polls %lu answered %lu undecodable %lu badbits %lu\n", tm.linked(), (unsigned long)s.polls,
           (unsigned long)s.answered, (unsigned long)s.undecodable, (unsigned long)s.badWireBits);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// BasicRead - read an RX8R's SBUS pin on an ESP32 (ESP-IDF) and print what the radio is doing.
// Wiring: RX8R SBUS signal -> SBUS_RX pin (through the level shifter), common GND.
#include <cstdio>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>

#include "SbusReceiver.h"

static constexpr gpio_num_t SBUS_RX = GPIO_NUM_NC;  // TODO: set to the real pin

extern "C" void app_main() {
  auto rc = sbus::Receiver::create(UART_NUM_1, SBUS_RX);
  if (!rc) {
    printf("SBUS init failed: %s\n", esp_err_to_name(rc.error()));
    return;
  }
  rc->decoder.startCalibration(0x0003);  // CH1 + CH2 sticks: keep them untouched for ~1 s

  int64_t lastPrint = 0;
  for (;;) {
    rc->update();

    if (esp_timer_get_time() - lastPrint >= 200000) {  // every 200 ms
      lastPrint = esp_timer_get_time();
      if (!rc->connected()) {
        printf("no signal\n");
      } else {
        printf("x %+.2f  y %+.2f  SH %d | ok %lu rejected %lu\n",
               rc->decoder.axis(1), rc->decoder.axis(2), rc->decoder.on(3),
               (unsigned long)rc->decoder.framesAccepted(),
               (unsigned long)rc->decoder.framesRejected());
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

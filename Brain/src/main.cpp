// Brain bring-up demo: starts every part that has pins, then prints all readings twice a second.
// Useful as a first hardware test of each part. The real firmware (tasks, CAN, ...) comes later.
#include <cstdio>

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "Brain.hpp"

static constexpr const char* TAG = "main";

extern "C" void app_main() {
    vTaskDelay(pdMS_TO_TICKS(1000));   // give the serial monitor time to connect
    ESP_LOGI(TAG, "Brain booted");

    static brain::Brain board;         // static: lives forever, not on app_main's small stack
    board.begin();

    int64_t lastPrint = 0;
    for (;;) {
        if (auto* rc = board.rc()) rc->update();   // SBUS wants frequent polling

        if (esp_timer_get_time() - lastPrint >= 500'000) {
            lastPrint = esp_timer_get_time();

            if (auto t = board.boardTempC()) printf("temp %.1f C  ", *t);
            if (auto h = board.headingDeg()) printf("heading %.0f deg  ", *h);
            if (auto d = board.distanceFrontCm()) printf("front %.0f cm  ", *d);
            if (auto d = board.distanceBackCm()) printf("back %.0f cm  ", *d);
            if (auto g = board.gps()) {
                if (g->valid) printf("gps %.6f,%.6f sats %u  ", g->latDeg, g->lonDeg, g->satellites);
                else printf("gps no fix (sats %u)  ", g->satellites);
            }
            if (auto c = board.time()) printf("%04u-%02u-%02u %02u:%02u:%02u  ", c->year, c->month, c->day, c->hour, c->minute, c->second);
            if (auto v = board.dipValue()) printf("dip %u  ", *v);
            if (auto* rc = board.rc()) {
                if (rc->connected()) printf("rc x %+.2f y %+.2f", rc->decoder.axis(1), rc->decoder.axis(2));
                else printf("rc no signal");
            }
            printf("\n");
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

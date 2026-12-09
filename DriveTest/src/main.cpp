// DriveTest: a stand-in "drive" for testing the Brain's messages over ESP-NOW (CAN is not ready).
// What a real drive does with the same frames:
//   - every command (ID 0x100) goes through CommandWatch: corrupt, repeated and old ones are ignored
//   - no valid command for 100 ms, or "not armed" -> motors stop. Here: it prints STOP instead of driving.
//   - it answers each accepted command with a 0x180 frame (here: it echoes what it was told, as if the
//     motors followed perfectly), so the Brain can see the round trip.
// Prints a line every 500 ms, and immediately whenever the state changes.
#include <cstdio>

#include <esp_log.h>
#include <esp_mac.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "CommandWatch.h"
#include "EspNowTransport.h"
#include "LinkFrame.h"

static constexpr const char* TAG = "drivetest";

static const char* reasonText(drivelink::Reason r) {
    switch (r) {
        case drivelink::Reason::Ok:            return "DRIVE";
        case drivelink::Reason::NeverReceived: return "STOP (nothing received yet)";
        case drivelink::Reason::TimedOut:      return "STOP (no command for 100 ms)";
        case drivelink::Reason::NotArmed:      return "STOP (not armed)";
    }
    return "?";
}

extern "C" void app_main() {
    vTaskDelay(pdMS_TO_TICKS(1000));
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    const auto printMac = [&mac]() {
        printf("MAC (Wi-Fi station / ESP-NOW): %02X:%02X:%02X:%02X:%02X:%02X\n",
               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    };
    printf("DriveTest booted.\n");
    printMac();

    static drivelink::EspNowTransport link;
    static drivelink::CommandWatch watch(100);

    const esp_err_t e = link.begin();   // broadcast: hears the Brain, answers the Brain
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW failed to start: %s", esp_err_to_name(e));
        for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
    }

    drivelink::Reason lastReason = drivelink::Reason::NeverReceived;
    int64_t lastPrint = 0, lastMac = 0;
    uint32_t lastAccepted = 0;

    for (;;) {
        const uint32_t nowMs = static_cast<uint32_t>(esp_timer_get_time() / 1000);

        for (drivelink::Frame f; link.receive(f);) {
            if (watch.feed(f, nowMs)) {
                const drivelink::Output o = watch.current(nowMs);
                drivelink::DriveState s;
                s.left = o.left;
                s.right = o.right;
                s.faults = 0;
                s.counter = watch.lastCounter();
                link.send(drivelink::encode(s));
            }
        }

        const drivelink::Output out = watch.current(nowMs);
        const int64_t now = esp_timer_get_time();
        if (now - lastMac >= 5'000'000) {   // repeat the MAC, so it is easy to catch in the monitor
            lastMac = now;
            printMac();
        }
        const bool changed = out.reason != lastReason;
        if (changed || now - lastPrint >= 500'000) {
            lastPrint = now;
            lastReason = out.reason;
            const auto& ls = link.stats();
            const uint32_t perSecond = (watch.accepted() - lastAccepted) * 2;   // 500 ms window
            lastAccepted = watch.accepted();
            // Undo the mixing so it reads like the sticks: forward = average of the tracks,
            // turn = half the difference (right track faster = turning left). Per mille: 1000 = full.
            const int fwd = (out.left + out.right) / 2;
            const int turn = (out.right - out.left) / 2;
            printf("%s%-30s forward %+5d (%s)  turn %+5d (%s)  [left track %+5d  right track %+5d] | cmd #%3u  age %4lu ms  %3lu/s | accepted %lu  missed %lu  ignored %lu  bad %lu\n",
                   changed ? ">> " : "   ", reasonText(out.reason),
                   fwd, fwd > 20 ? "forward" : (fwd < -20 ? "back" : "-"),
                   turn, turn > 20 ? "left" : (turn < -20 ? "right" : "-"),
                   out.left, out.right,
                   watch.lastCounter(), static_cast<unsigned long>(watch.ageMs(nowMs) > 99999 ? 99999 : watch.ageMs(nowMs)),
                   static_cast<unsigned long>(perSecond),
                   static_cast<unsigned long>(watch.accepted()), static_cast<unsigned long>(watch.missed()),
                   static_cast<unsigned long>(watch.ignored()), static_cast<unsigned long>(ls.bad));
        }
        // At least one tick: with the default 100 Hz tick, pdMS_TO_TICKS(2) is 0 and the loop would
        // never let the idle task run (task watchdog).
        vTaskDelay(1);
    }
}

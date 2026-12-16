// MAIN-MCU SIMULATOR: flash this on the second ESP32.
//  - sends SetSpeed @100 Hz (sine sweep -1..1, 10 s period)
//  - sends Heartbeat @20 Hz
//  - optionally sends an ErrorMsg every N seconds
//  - optionally goes completely silent for 1 s every 20 s (tests the drive's link-lost watchdog)
//  - prints received traffic counters + comms stats once per second
//
// Wiring: SIM TX(17) -> DRIVE RX(18), SIM RX(18) <- DRIVE TX(17), GND <-> GND.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <numbers>

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "Comms/CommsController.hpp"
#include "Comms/Messages.hpp"
#include "Comms/UartComm.hpp"

using namespace drive;
using namespace std::chrono_literals;

// ---- must match the drive MCU ----
static constexpr comms::NodeId kMainNode  = 1;
static constexpr comms::NodeId kDriveNode = 2;
static constexpr int kBaud = 921600;
static constexpr int kTxPin = 18;
static constexpr int kRxPin = 19;

// ---- test knobs ----
static constexpr bool kSimulateDropouts = true;   // 1 s of silence every 20 s
static constexpr int  kErrorEveryS      = 0;      // 0 = never, else send ErrorMsg every N s

static constexpr const char* TAG = "sim";

struct SimHandler {
    std::atomic<std::uint32_t> motor{0}, imu{0}, errors{0}, linkLost{0}, linkRestored{0};
    std::atomic<float> lastRpm{0.0f};

    void on(const comms::msg::SensorMotor& m, const comms::Header&) { ++motor; lastRpm = m.rpm; }
    void on(const comms::msg::SensorImu&, const comms::Header&)     { ++imu; }
    void on(const comms::msg::ErrorMsg&, const comms::Header&)      { ++errors; }
    void onLinkLost()     { ++linkLost; }
    void onLinkRestored() { ++linkRestored; }
};

using Comms = comms::CommsController<comms::UartComm, SimHandler, comms::Messages>;

extern "C" void app_main() {
    vTaskDelay(pdMS_TO_TICKS(2000));  // let USB/monitor reconnect

    static comms::UartComm uart({.port = UART_NUM_1, .txPin = kTxPin, .rxPin = kRxPin, .baud = kBaud});
    if (!uart.ok()) {
        ESP_LOGE(TAG, "UART init failed");
        return;
    }
    static SimHandler handler;
    static Comms ctl(uart, handler, {.self = kMainNode, .linkTimeout = 500ms});

    const std::int64_t t0 = esp_timer_get_time();
    std::int64_t nextSpeed = t0, nextHb = t0, nextPrint = t0 + 1'000'000, nextError = t0;
    int lastErrorSec = 0;

    ESP_LOGI(TAG, "main simulator running");
    for (;;) {
        const std::int64_t now = esp_timer_get_time();
        const double tSec = static_cast<double>(now - t0) / 1e6;
        const bool silent = kSimulateDropouts && (static_cast<int>(tSec) % 20) == 19;

        if (!silent) {
            if (now >= nextSpeed) {
                nextSpeed += 10'000;  // 100 Hz
                const float v = static_cast<float>(std::sin(2.0 * std::numbers::pi * tSec / 10.0));
                ctl.send(kDriveNode, comms::msg::SetSpeed{.speed = v});
            }
            if (now >= nextHb) {
                nextHb += 50'000;  // 20 Hz
                ctl.send(kDriveNode,
                         comms::msg::Heartbeat{.uptimeMs = static_cast<std::uint32_t>(now / 1000)});
            }
            if (kErrorEveryS > 0 && static_cast<int>(tSec) / kErrorEveryS != lastErrorSec) {
                lastErrorSec = static_cast<int>(tSec) / kErrorEveryS;
                ctl.send(kDriveNode, comms::msg::ErrorMsg{.faults = 0x1, .limit = 0.0f, .health = 2});
            }
        }

        ctl.poll();  // RX dispatch + TX flush (runs even while "silent" so we still receive)

        if (now >= nextPrint) {
            nextPrint += 1'000'000;
            const auto s = ctl.stats();
            printf("[%5.1fs] link=%d rxOk=%lu crc=%lu bad=%lu unk=%lu | txOk=%lu fail=%lu ovw=%lu critDrop=%lu"
                   " | motor=%lu imu=%lu err=%lu rpm=%.1f lost=%lu restored=%lu%s\n",
                   tSec, ctl.linkUp(), (unsigned long)s.rxOk, (unsigned long)s.rxCrcErr,
                   (unsigned long)s.rxBad, (unsigned long)s.rxUnknown, (unsigned long)s.txOk,
                   (unsigned long)s.txFail, (unsigned long)s.txOverwritten, (unsigned long)s.critDropped,
                   (unsigned long)handler.motor.load(), (unsigned long)handler.imu.load(),
                   (unsigned long)handler.errors.load(), handler.lastRpm.load(),
                   (unsigned long)handler.linkLost.load(), (unsigned long)handler.linkRestored.load(),
                   silent ? "  [SILENT]" : "");
            fflush(stdout);
        }

        // 1 ms where FREERTOS_HZ=1000; otherwise one tick (10 ms) so we never busy-spin the idle task
        vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(1)));
    }
}
// Brain live view: starts every part that has pins, prints everything it reads once a second
// (failures included, with the reason), shows all 16 RC channels, and sends the readings to the
// radio over S.Port. In the "selftest" build it runs the pin check instead (SelfTest.cpp).
// The real firmware (tasks, CAN, ...) comes later.
#include <cstdio>
#include <expected>

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "Brain.hpp"
#include "Commander.hpp"
#include "DeviceInfo.hpp"
#include "Telemetry.hpp"
#include "EspNowTransport.h"
#include "LinkFrame.h"
#include "Mixer.h"
#ifdef BRAIN_SELFTEST
#include "SelfTest.hpp"
#endif

static constexpr const char* TAG = "main";

// Why a read failed, in words: "not up" = the part never started (no pins, not found at boot).
template <typename T>
static const char* why(const std::expected<T, esp_err_t>& r) {
    return r.error() == ESP_ERR_INVALID_STATE ? "not up" : esp_err_to_name(r.error());
}

extern "C" void app_main() {
    vTaskDelay(pdMS_TO_TICKS(1000));   // give the serial monitor time to connect
    ESP_LOGI(TAG, "Brain booted");
    brain::printMac();

#ifdef BRAIN_SELFTEST
    brain::selftest::run();            // selftest build: pin check, repeats forever, never returns
#endif

    static brain::Brain board;         // static: lives forever, not on app_main's small stack
    static brain::Telemetry telemetry;
    board.begin();

    if (brain::pins::assigned(brain::pins::SportTx)) {
        const esp_err_t e = telemetry.begin(brain::pins::SportTx);
        if (e != ESP_OK) ESP_LOGW(TAG, "S.Port telemetry not started: %s", esp_err_to_name(e));
    } else {
        ESP_LOGW(TAG, "S.Port telemetry skipped: pin not assigned");
    }

    // Messages to the drive: ESP-NOW to that one board for now (CAN later). link.begin() with no MAC = broadcast.
    static brain::Commander commander;
    static drivelink::EspNowTransport link;
    drivelink::MixConfig mixCfg;                   // flip invertThrottle / invertTurn here if a direction is wrong
    static const uint8_t kDriveMac[6] = {0x80, 0xB5, 0x4E, 0xC7, 0x17, 0xF4};   // the DriveTest board
    {
        const esp_err_t e = link.begin(kDriveMac);
        if (e != ESP_OK) ESP_LOGW(TAG, "ESP-NOW not started: %s", esp_err_to_name(e));
    }
    uint8_t counter = 0;
    int64_t lastSend = 0;
    brain::DriveRequest req;
    drivelink::Tracks tracks;
    uint32_t replies = 0;
    drivelink::DriveState lastReply;

    std::expected<brain::Vector3, esp_err_t> mag = std::unexpected(ESP_ERR_INVALID_STATE);
    std::expected<float, esp_err_t> heading = std::unexpected(ESP_ERR_INVALID_STATE);
    std::expected<float, esp_err_t> front   = std::unexpected(ESP_ERR_INVALID_STATE);
    std::expected<brain::GpsFix, esp_err_t> gps = std::unexpected(ESP_ERR_INVALID_STATE);

    int64_t lastSample = 0, lastPrint = 0;
    for (;;) {
        if (auto* rc = board.rc()) rc->update();   // SBUS wants frequent polling

        const int64_t now = esp_timer_get_time();

        // Command to the drive: every 20 ms (50 Hz) even if nothing changed, so silence on the
        // other end always means "something is broken". Not armed / no link = zeros, still sent.
        if (now - lastSend >= 20'000) {
            lastSend = now;
            req = commander.update(board.rc());
            tracks = drivelink::mix(req.v, req.w, mixCfg);
            drivelink::Command c;
            c.left = drivelink::toWire(tracks.left);
            c.right = drivelink::toWire(tracks.right);
            c.armed = req.armed;
            c.counter = counter++;
            link.send(drivelink::encode(c));
        }
        for (drivelink::Frame f; link.receive(f);) {
            drivelink::DriveState ds;
            if (drivelink::decode(f, ds)) { lastReply = ds; replies++; }
        }

        // Read the sensors 4 times a second (the GPS wants to be drained every 100-500 ms)
        // and hand the fresh values to the radio.
        if (now - lastSample >= 250'000) {
            lastSample = now;
            heading = board.headingDeg();
            mag     = board.magneticGauss();
            front   = board.distanceFrontCm();   // blocks ~30 ms
            gps     = board.gps();
            if (heading) telemetry.setHeadingDeg(*heading);
            if (front)   telemetry.setFrontDistanceCm(*front);
            if (mag)     telemetry.setMagneticGauss(mag->x, mag->y, mag->z);
            if (gps)   { telemetry.setSatellites(gps->satellites); telemetry.setGps(*gps); }
            telemetry.setUptimeS(static_cast<uint32_t>(now / 1'000'000));
        }

        if (now - lastPrint >= 1'000'000) {
            lastPrint = now;
            printf("\n---- %lld s ----\n", static_cast<long long>(now / 1'000'000));

            if (auto t = board.boardTempC()) printf("temp     %.1f C\n", *t);
            else printf("temp     --  (%s)\n", why(t));

            if (auto m = board.magneticGauss()) {
                printf("compass  heading %.0f deg   field x %.2f  y %.2f  z %.2f gauss\n",
                       brain::devices::headingDeg(m->x, m->y), m->x, m->y, m->z);
            } else printf("compass  --  (%s)\n", why(m));

            if (auto c = board.time()) {
                printf("clock    %04u-%02u-%02u %02u:%02u:%02u", c->year, c->month, c->day, c->hour, c->minute, c->second);
                if (auto lost = board.clockLostPower(); lost && *lost) printf("   (lost power: time not trustworthy, set it)");
                printf("\n");
            } else printf("clock    --  (%s)\n", why(c));

            if (gps) {
                if (gps->valid) {
                    printf("gps      fix %.6f, %.6f   alt %.0f m   speed %.1f m/s   course %.0f deg   sats %u\n",
                           gps->latDeg, gps->lonDeg, gps->altitudeM, gps->speedMps, gps->courseDeg, gps->satellites);
                } else {
                    printf("gps      talking, no fix yet (sats %u)\n", gps->satellites);
                }
            } else printf("gps      --  (%s)\n", why(gps));

            if (front) printf("front    %.0f cm\n", *front);
            else printf("front    --  (%s)\n", why(front));
            if (auto back = board.distanceBackCm()) printf("back     %.0f cm\n", *back);
            else printf("back     --  (%s)\n", why(back));

            if (auto* rc = board.rc()) {
                if (rc->connected()) {
                    printf("rc       link up   ch:");
                    for (int ch = 1; ch <= 16; ch++) printf(" %u", rc->decoder.raw(ch));
                    printf("\n");
                } else {
                    printf("rc       no signal (receiver off, or not bound to the radio)\n");
                }
                printf("         frames ok %lu  rejected %lu\n",
                       static_cast<unsigned long>(rc->decoder.framesAccepted()),
                       static_cast<unsigned long>(rc->decoder.framesRejected()));
                // Raw bytes on the SBUS pin. A good frame starts 0F and ends 00 (25 bytes).
                // 0 bytes = nothing arrives (wrong pin, no common ground, receiver off).
                // Bytes but never 0F...00 = wrong pin type (PWM/S.Port) or the radio is not bound.
                uint8_t raw[sbus::kFrameSize];
                rc->lastBytes(raw);
                printf("         bytes in %lu  parser %s  last 25:",
                       static_cast<unsigned long>(rc->bytesReceived()), rc->parser().locked() ? "locked" : "searching");
                for (uint8_t b : raw) printf(" %02X", b);
                printf("\n");
            } else printf("rc       --  (not up)\n");

            const auto& ls = link.stats();
            // Sticks first (what you do), then the track speeds the mixer makes of them (what the drive gets).
            // The two tracks MIX: forward + sideways changes BOTH tracks, that is how a tracked vehicle steers.
            printf("drive    %s   throttle %+.2f (%s)   turn %+.2f (%s)   ->   left track %d   right track %d   (%s)\n",
                   req.armed ? "ARMED " : "safe  ",
                   req.v, req.v > 0.02f ? "forward" : (req.v < -0.02f ? "back" : "-"),
                   req.w, req.w > 0.02f ? "left" : (req.w < -0.02f ? "right" : "-"),
                   drivelink::toWire(tracks.left), drivelink::toWire(tracks.right), req.note);
            printf("         esp-now sent %lu  failed %lu  |  drive replies %lu (answers command #%u: left %d right %d)\n",
                   static_cast<unsigned long>(ls.sent), static_cast<unsigned long>(ls.sendFailed),
                   static_cast<unsigned long>(replies), lastReply.counter, lastReply.left, lastReply.right);

            if (telemetry.up()) {
                const sport::Stats s = telemetry.stats();
                printf("s.port   %s   polls %lu  answered %lu  undecodable %lu  bad bits %lu\n",
                       telemetry.linked() ? "linked" : "waiting for the receiver to accept us",
                       static_cast<unsigned long>(s.polls), static_cast<unsigned long>(s.answered),
                       static_cast<unsigned long>(s.undecodable), static_cast<unsigned long>(s.badWireBits));
                // What the radio side sends: poll IDs seen (physical ID: count), and what we answered.
                const sport::Diag d = telemetry.diag();
                printf("         polled IDs:");
                bool any = false;
                for (int id = 0; id < 32; id++) {
                    if (d.idCount[id]) { printf("  %d:%lu%s", id, static_cast<unsigned long>(d.idCount[id]), id == 13 ? "(us)" : ""); any = true; }
                }
                if (!any) printf("  none");
                printf("   last poll byte %02X\n", d.lastPollByte);
                printf("         we sent (%d bytes):", d.lastReplyLen);
                for (int i = 0; i < d.lastReplyLen; i++) printf(" %02X", d.lastReply[i]);
                printf("\n");
            } else printf("s.port   --  (not started)\n");
        }

        vTaskDelay(1);   // one tick (10 ms at the default 100 Hz): pdMS_TO_TICKS(5) would be 0 and never yield
    }
}

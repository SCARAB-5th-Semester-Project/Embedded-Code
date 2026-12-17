#include "Telemetry.h"
#include "Monitor.h"

#include <cmath>
#include <iterator>

namespace {

namespace appid = sport::appid;
namespace value = sport::value;

constexpr int PHYSICAL_ID = 13; // answered on the bench, no real FrSky sensor of ours uses it

// Core 1 is shared with loop(). Above the motor and sensor threads (6), so a poll is never late;
// those threads can move to core 0 meanwhile.
constexpr BaseType_t TASK_CORE = 1;
constexpr UBaseType_t TASK_PRIORITY = 10;

// The receiver polls every ~12 ms. A poll takes ~0.4 ms, with our reply up to ~3.2 ms. Sleep through
// most of the rest, and be back listening ~3 ms before the next one.
constexpr uint32_t SLEEP_AFTER_OTHER_MS = 8;
constexpr uint32_t SLEEP_AFTER_ANSWER_MS = 5;
constexpr uint32_t SLEEP_AFTER_NOISE_MS = 2;
constexpr uint32_t SLEEP_NO_RECEIVER_MS = 100;

template <typename Convert>
void setOrClear(sport::Sensor& sensor, int slot, const std::optional<float>& reading, Convert convert) {
    if (reading && std::isfinite(*reading)) {
        sensor.set(slot, convert(*reading));
    } else {
        sensor.clear(slot);
    }
}

} // namespace

bool Telemetry::begin(int pin, bool withGps) {
    if (started_ || pin < 0) {
        return started_;
    }

    const esp_err_t err = sensor_.begin(static_cast<gpio_num_t>(pin), PHYSICAL_ID);
    if (err != ESP_OK) {
        Monitor.printf("Smart Port failed on GPIO%d: %s\n", pin, esp_err_to_name(err));
        return false;
    }

    rpm_ = sensor_.addSlot(appid::Rpm);
    state_ = sensor_.addSlot(appid::Custom + 2);
    duty_ = sensor_.addSlot(appid::Custom + 1);
    tilt_ = sensor_.addSlot(appid::Custom);
    accX_ = sensor_.addSlot(appid::AccX);
    accY_ = sensor_.addSlot(appid::AccY);
    accZ_ = sensor_.addSlot(appid::AccZ);
    if (withGps) {
        gpsLat_ = sensor_.addSlot(appid::GpsLatLon);
        gpsLon_ = sensor_.addSlot(appid::GpsLatLon);
        gpsAlt_ = sensor_.addSlot(appid::GpsAlt);
        gpsSpeed_ = sensor_.addSlot(appid::GpsSpeed);
        gpsCourse_ = sensor_.addSlot(appid::GpsCourse);
    }

    started_ = xTaskCreatePinnedToCore(taskEntry, "sport", 4096, this, TASK_PRIORITY, nullptr,
                                       TASK_CORE) == pdPASS;
    if (!started_) {
        Monitor.println("Failed to create Smart Port task");
    }
    return started_;
}

void Telemetry::taskEntry(void* parameter) {
    sport::Sensor& sensor = static_cast<Telemetry*>(parameter)->sensor_;
    for (;;) {
        uint32_t sleepMs = SLEEP_NO_RECEIVER_MS;
        switch (sensor.service()) {
            case sport::Poll::Answered:    sleepMs = SLEEP_AFTER_ANSWER_MS; break;
            case sport::Poll::Other:       sleepMs = SLEEP_AFTER_OTHER_MS; break;
            case sport::Poll::Undecodable: sleepMs = SLEEP_AFTER_NOISE_MS; break;
            case sport::Poll::None:        break;
        }
        vTaskDelay(pdMS_TO_TICKS(sleepMs));
    }
}

void Telemetry::update(const drive::DriveReadings& readings) {
    sensor_.set(state_, static_cast<uint32_t>(readings.state));
    setOrClear(sensor_, rpm_, readings.rpm, value::whole);
    setOrClear(sensor_, duty_, readings.dutyPct, value::whole);
    setOrClear(sensor_, tilt_, readings.tiltDeg, value::whole);

    std::optional<float> x, y, z;
    if (readings.accelG) {
        x = readings.accelG->x;
        y = readings.accelG->y;
        z = readings.accelG->z;
    }
    setOrClear(sensor_, accX_, x, value::accel);
    setOrClear(sensor_, accY_, y, value::accel);
    setOrClear(sensor_, accZ_, z, value::accel);
}

void Telemetry::updateGps(const brain::devices::GpsFix& fix) {
    if (!fix.valid) {
        clearGps();
        return;
    }
    sensor_.set(gpsLat_, value::gpsLat(fix.latDeg));
    sensor_.set(gpsLon_, value::gpsLon(fix.lonDeg));
    sensor_.set(gpsAlt_, value::gpsAlt(fix.altitudeM));
    sensor_.set(gpsSpeed_, value::gpsSpeed(fix.speedMps));
    sensor_.set(gpsCourse_, value::gpsCourse(fix.courseDeg));
}

void Telemetry::clearGps() {
    for (const int slot : {gpsLat_, gpsLon_, gpsAlt_, gpsSpeed_, gpsCourse_}) {
        sensor_.clear(slot);
    }
}

void Telemetry::report(Print& out, uint32_t highPercent) {
    const sport::Stats now = sensor_.stats();
    const uint32_t polls = now.polls - last_.polls;
    const uint32_t answered = now.answered - last_.answered;
    const uint32_t noise = now.undecodable - last_.undecodable;
    const uint32_t badBits = now.badWireBits - last_.badWireBits;
    last_ = now;

    const char* meaning = "";
    if (linked()) {
        meaning = "LINKED, the radio gets our data";
        ignoredSeconds_ = 0;
    } else if (badBits > 0) {
        meaning = "not linked: something else holds the wire while we answer (one-way level shifter?)";
    } else if (answered > 0) {
        meaning = "not linked: the receiver asks for us but ignores the answer (one-way level shifter, or timing)";
    } else if (polls > 0) {
        meaning = "not linked: the receiver asks, but not for our ID yet";
    } else if (noise > 0) {
        meaning = "not linked: signals arrive, but they are not S.Port (SBUS wire, or noise)";
    } else if (highPercent > 90) {
        meaning = "not linked: wire always high, it should rest low (wrong pin on the receiver, or 5V/3V3)";
    } else {
        meaning = "not linked: wire is silent (not connected, wrong port, or telemetry is off in the receiver)";
    }
    out.printf("SPORT %s | per second: polls %lu answered %lu garbage %lu badbits %lu, reply delay %u us\n", meaning,
               static_cast<unsigned long>(polls), static_cast<unsigned long>(answered),
               static_cast<unsigned long>(noise), static_cast<unsigned long>(badBits),
               static_cast<unsigned int>(sensor_.replyDelay()));

    if (!linked() && answered > 0 && ++ignoredSeconds_ >= 5) {
        ignoredSeconds_ = 0;
        static constexpr uint16_t DELAYS[] = {40, 100, 160, 250, 400, 650};
        size_t next = 0;
        while (next < std::size(DELAYS) && DELAYS[next] <= sensor_.replyDelay()) ++next;
        sensor_.setReplyDelay(DELAYS[next % std::size(DELAYS)]);
    }
}

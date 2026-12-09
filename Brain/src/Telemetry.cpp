#include "Telemetry.hpp"

#include <cmath>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace brain {

namespace {

constexpr int kPhysicalId = 13;   // S.Port sensor ID: any one no real sensor on the model uses
constexpr int kSensorCore = 1;    // the reply is bit-banged with interrupts off: keep it off core 0

// FrSky GPS packing: minutes x 10000 in the low 30 bits, bit 30 = longitude, bit 31 = south/west.
uint32_t packLatLon(double deg, bool isLongitude) {
    uint32_t v = static_cast<uint32_t>(std::fabs(deg) * 60.0 * 10000.0 + 0.5) & 0x3FFFFFFFu;
    if (isLongitude) v |= 0x40000000u;
    if (deg < 0) v |= 0x80000000u;
    return v;
}

} // namespace

esp_err_t Telemetry::begin(gpio_num_t pin) {
    esp_err_t e = sensor_.begin(pin, kPhysicalId);
    if (e != ESP_OK) return e;

    heading_  = sensor_.addSlot(sport::appid::Temp1);
    distance_ = sensor_.addSlot(sport::appid::Temp2);
    lat_      = sensor_.addSlot(sport::appid::GpsLatLon);
    lon_      = sensor_.addSlot(sport::appid::GpsLatLon);
    alt_      = sensor_.addSlot(sport::appid::GpsAlt);
    speed_    = sensor_.addSlot(sport::appid::GpsSpeed);
    course_   = sensor_.addSlot(sport::appid::GpsCourse);
    magX_     = sensor_.addSlot(sport::appid::AccX);
    magY_     = sensor_.addSlot(sport::appid::AccY);
    magZ_     = sensor_.addSlot(sport::appid::AccZ);
    sats_     = sensor_.addSlot(sport::appid::Fuel);
    uptime_   = sensor_.addSlot(sport::appid::Rpm);

    if (xTaskCreatePinnedToCore(&Telemetry::task, "sport", 4096, &sensor_, 5, nullptr, kSensorCore) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    up_ = true;
    return ESP_OK;
}

void Telemetry::task(void* sensor) {
    auto* s = static_cast<sport::Sensor*>(sensor);
    for (;;) s->service();   // waits for the next poll and answers it; never yields (see SportSensor.h)
}

void Telemetry::setHeadingDeg(float deg) {
    if (up_) sensor_.set(heading_, static_cast<uint32_t>(std::lround(deg)));
}

void Telemetry::setFrontDistanceCm(float cm) {
    if (up_) sensor_.set(distance_, static_cast<uint32_t>(std::lround(cm)));
}

void Telemetry::setSatellites(unsigned count) {
    if (up_) sensor_.set(sats_, count);
}

void Telemetry::setMagneticGauss(float x, float y, float z) {
    if (!up_) return;
    auto steps = [](float g) { return static_cast<uint32_t>(static_cast<int32_t>(std::lround(g * 100.0f))); };   // 0.01 gauss, signed
    sensor_.set(magX_, steps(x));
    sensor_.set(magY_, steps(y));
    sensor_.set(magZ_, steps(z));
}

void Telemetry::setUptimeS(uint32_t seconds) {
    if (up_) sensor_.set(uptime_, seconds);
}

void Telemetry::setGps(const devices::GpsFix& f) {
    if (!up_ || !f.valid) return;
    sensor_.set(lat_,    packLatLon(f.latDeg, false));
    sensor_.set(lon_,    packLatLon(f.lonDeg, true));
    sensor_.set(alt_,    static_cast<uint32_t>(static_cast<int32_t>(std::lround(f.altitudeM * 100.0f))));   // cm
    sensor_.set(speed_,  static_cast<uint32_t>(std::lround(f.speedMps * 1.943844f * 1000.0f)));            // knots x 1000
    sensor_.set(course_, static_cast<uint32_t>(std::lround(f.courseDeg * 100.0f)));                         // degrees x 100
}

} // namespace brain

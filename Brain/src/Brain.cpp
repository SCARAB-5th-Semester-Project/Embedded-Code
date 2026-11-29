#include "Brain.hpp"

#include <esp_log.h>

namespace brain {

namespace {

constexpr const char* TAG = "brain";

// Logs why a part didn't come up, in one consistent format.
void logFail(const char* part, esp_err_t e) {
    ESP_LOGW(TAG, "%-10s not up: %s", part, esp_err_to_name(e));
}
void logNoPins(const char* part) {
    ESP_LOGW(TAG, "%-10s skipped: pins not assigned yet (BoardPins.hpp)", part);
}

// Adds a device to a bus and runs its create(). Returns the device or the first error.
template <typename Part, typename... Args>
std::expected<Part, esp_err_t> attach(drive::physical::I2CBus& bus, uint8_t address, uint32_t hz,
                                      Args&&... args) {
    auto dev = bus.addDevice(address, hz);
    if (!dev) return std::unexpected(dev.error());
    return Part::create(std::move(*dev), std::forward<Args>(args)...);
}

constexpr esp_err_t kNotUp = ESP_ERR_INVALID_STATE;

} // namespace

void Brain::begin() {
    startBusA();
    startBusB();
    startUltrasonic();
    startRc();
    logStatus();
}

void Brain::startBusA() {
    if (!pins::assigned(pins::I2cASda) || !pins::assigned(pins::I2cAScl)) {
        logNoPins("I2C bus A");
        return;
    }
    auto bus = drive::physical::I2CBus::create(pins::I2cASda, pins::I2cAScl, ports::I2cA);
    if (!bus) return logFail("I2C bus A", bus.error());
    busA_.emplace(std::move(*bus));
    status_.busA = true;

    if (auto c = attach<devices::Mmc34160<Dev>>(*busA_, i2c::Compass, i2c::Fast)) {
        compass_.emplace(std::move(*c));
        status_.compass = true;
    } else logFail("compass", c.error());

    if (auto r = attach<devices::Ds3231<Dev>>(*busA_, i2c::Rtc, i2c::Fast)) {
        rtc_.emplace(std::move(*r));
        status_.rtc = true;
    } else logFail("rtc", r.error());

    if constexpr (i2c::ExpanderOnBusA) {
        if (auto x = attach<devices::Pcf8574<Dev>>(*busA_, i2c::Expander, i2c::Standard, expander::InputMask)) {
            expander_.emplace(std::move(*x));
            status_.expander = true;
        } else logFail("expander", x.error());
    }
    // OLED (0x3C) lives here too: the driver exists on the main branch, not ported yet.
}

void Brain::startBusB() {
    if (!pins::assigned(pins::I2cBSda) || !pins::assigned(pins::I2cBScl)) {
        logNoPins("I2C bus B");
        return;
    }
    auto bus = drive::physical::I2CBus::create(pins::I2cBSda, pins::I2cBScl, ports::I2cB);
    if (!bus) return logFail("I2C bus B", bus.error());
    busB_.emplace(std::move(*bus));
    status_.busB = true;

    if (auto t = attach<drive::physical::LM75A<Dev>>(*busB_, i2c::BoardTemp, i2c::Fast)) {
        boardTemp_.emplace(std::move(*t));
        status_.boardTemp = true;
    } else logFail("board temp", t.error());

    if (auto g = attach<devices::SamM10Q<Dev>>(*busB_, i2c::Gps, i2c::Fast)) {
        gps_.emplace(std::move(*g));
        status_.gps = true;
    } else logFail("gps", g.error());

    if constexpr (!i2c::ExpanderOnBusA) {
        if (auto x = attach<devices::Pcf8574<Dev>>(*busB_, i2c::Expander, i2c::Standard, expander::InputMask)) {
            expander_.emplace(std::move(*x));
            status_.expander = true;
        } else logFail("expander", x.error());
    }
}

void Brain::startUltrasonic() {
    if (pins::assigned(pins::UsFrontTrig) && pins::assigned(pins::UsFrontEcho)) {
        if (auto s = devices::HcSr04::create(pins::UsFrontTrig, pins::UsFrontEcho)) {
            usFront_.emplace(std::move(*s));
            status_.usFront = true;
        } else logFail("us front", s.error());
    } else logNoPins("us front");

    if (pins::assigned(pins::UsBackTrig) && pins::assigned(pins::UsBackEcho)) {
        if (auto s = devices::HcSr04::create(pins::UsBackTrig, pins::UsBackEcho)) {
            usBack_.emplace(std::move(*s));
            status_.usBack = true;
        } else logFail("us back", s.error());
    } else logNoPins("us back");
}

void Brain::startRc() {
    if (!pins::assigned(pins::SbusRx)) return logNoPins("rc (sbus)");
    if (auto r = sbus::Receiver::create(ports::Sbus, pins::SbusRx)) {
        rc_.emplace(std::move(*r));
        status_.rc = true;
    } else logFail("rc (sbus)", r.error());
}

void Brain::logStatus() const {
    auto s = [](bool up) { return up ? "up" : "--"; };
    ESP_LOGI(TAG, "busA %s  busB %s | temp %s  compass %s  rtc %s  gps %s  expander %s | us front %s  back %s | rc %s",
             s(status_.busA), s(status_.busB), s(status_.boardTemp), s(status_.compass), s(status_.rtc),
             s(status_.gps), s(status_.expander), s(status_.usFront), s(status_.usBack), s(status_.rc));
}

// ---------------------------------------------------------------- reads

std::expected<float, esp_err_t> Brain::boardTempC() {
    if (!boardTemp_) return std::unexpected(kNotUp);
    return boardTemp_->read();
}

std::expected<Vector3, esp_err_t> Brain::magneticGauss() {
    if (!compass_) return std::unexpected(kNotUp);
    return compass_->readGauss();
}

std::expected<float, esp_err_t> Brain::headingDeg() {
    auto m = magneticGauss();
    if (!m) return std::unexpected(m.error());
    return devices::headingDeg(m->x, m->y);
}

std::expected<float, esp_err_t> Brain::distanceFrontCm() {
    if (!usFront_) return std::unexpected(kNotUp);
    return usFront_->readCm();
}

std::expected<float, esp_err_t> Brain::distanceBackCm() {
    if (!usBack_) return std::unexpected(kNotUp);
    return usBack_->readCm();
}

std::expected<GpsFix, esp_err_t> Brain::gps() {
    if (!gps_) return std::unexpected(kNotUp);
    auto polled = gps_->poll();
    if (!polled) return std::unexpected(polled.error());
    return gps_->fix();
}

std::expected<DateTime, esp_err_t> Brain::time() {
    if (!rtc_) return std::unexpected(kNotUp);
    return rtc_->read();
}

esp_err_t Brain::setTime(const DateTime& t) {
    if (!rtc_) return kNotUp;
    return rtc_->set(t);
}

std::expected<bool, esp_err_t> Brain::clockLostPower() {
    if (!rtc_) return std::unexpected(kNotUp);
    return rtc_->lostPower();
}

std::expected<bool, esp_err_t> Brain::dip(uint8_t n) {
    if (!expander_) return std::unexpected(kNotUp);
    if (n >= expander::DipCount) return std::unexpected(ESP_ERR_INVALID_ARG);
    auto level = expander_->readPin(static_cast<uint8_t>(expander::DipFirstBit + n));
    if (!level) return std::unexpected(level.error());
    return expander::DipOnIsLow ? !*level : *level;
}

std::expected<uint8_t, esp_err_t> Brain::dipValue() {
    if (!expander_) return std::unexpected(kNotUp);
    auto port = expander_->readPort();
    if (!port) return std::unexpected(port.error());
    uint8_t v = static_cast<uint8_t>((*port >> expander::DipFirstBit) & ((1u << expander::DipCount) - 1));
    if (expander::DipOnIsLow) v = static_cast<uint8_t>(~v & ((1u << expander::DipCount) - 1));
    return v;
}

esp_err_t Brain::setLed(uint8_t n, bool on) {
    if (!expander_) return kNotUp;
    if (n >= expander::LedCount) return ESP_ERR_INVALID_ARG;
    const bool high = expander::LedActiveLow ? !on : on;
    return expander_->writePin(static_cast<uint8_t>(expander::LedFirstBit + n), high);
}

} // namespace brain

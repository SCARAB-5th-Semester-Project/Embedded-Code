#pragma once

#include "config.hpp"

namespace drive::physical {

template <RegisterDevice Dev, std::size_t Window>
std::expected<AS5600<Dev, Window>, esp_err_t> 
AS5600<Dev, Window>::create(Dev&& dev) {
    uint8_t status = 0;
    if (auto r = dev.readRegisters(regStatus, std::span{&status, 1}); r != ESP_OK) {
        return std::unexpected(r);
    }
    if (!(status & statusMagnetDetected)) {
        return std::unexpected(ESP_ERR_INVALID_STATE); // no magnet / wrong distance
    }
    return AS5600<Dev, Window>(std::move(dev));
}

template <RegisterDevice Dev, std::size_t Window>
std::expected<uint16_t, esp_err_t> 
AS5600<Dev, Window>::readRawAngle() {
    uint8_t buf[2];
    if (auto r = dev_.readRegisters(regRawAngle, std::span{buf}); r != ESP_OK) {
        return std::unexpected(r);
    }
    return static_cast<uint16_t>(((buf[0] << 8) | buf[1]) & angleMask);
}

template <RegisterDevice Dev, std::size_t Window>
std::expected<float, esp_err_t> 
AS5600<Dev, Window>::readTurns() {
    auto raw = readRawAngle();
    if (!raw) return std::unexpected(raw.error());
    return static_cast<float>(*raw) / countsPerRev;
}

template <RegisterDevice Dev, std::size_t Window>
std::expected<float, esp_err_t>
AS5600<Dev, Window>::readRpm(Clock::time_point now) {
    auto raw = readRawAngle();
    if (!raw) return std::unexpected(raw.error());

    if (count_ == 0) {
        lastRaw_ = *raw;                       // prime, no delta yet
    } else {
        // Shortest signed step on the 12-bit circle, accumulated into pos_.
        int32_t d = (static_cast<int32_t>(*raw) - lastRaw_) & angleMask;
        if (d >= countsPerRev / 2) d -= countsPerRev;
        pos_ += d;
        lastRaw_ = *raw;
    }

    // Decide before count_ changes: is there an older sample to difference against?
    const bool hasOldest = count_ > 0;

    // Oldest sample, read before it gets overwritten.
    // Full: head_ is the slot written Window calls ago. Not full: slot 0 is the first sample.
    const std::size_t oldestIdx = (count_ == ring_.size()) ? head_ : 0;
    const Sample oldest = ring_[oldestIdx];

    ring_[head_] = {pos_, now};
    head_ = (head_ + 1) % ring_.size();
    if (count_ < ring_.size()) ++count_;

    if (!hasOldest) return 0.0f;               // first call only primes

    const Clock::duration dt = now - oldest.t;
    if (dt <= Clock::duration::zero()) return rpm_; // same tick, keep last value

    const float seconds = std::chrono::duration<float>(dt).count();
    const float turns   = static_cast<float>(pos_ - oldest.counts) / countsPerRev;
    rpm_ = turns / seconds * 60.0f;
    return rpm_;
}

template <RegisterDevice Dev, std::size_t Window>
void AS5600<Dev, Window>::reset() {
    head_  = 0;
    count_ = 0;
    pos_   = 0;
    rpm_   = 0.0f;
}

} // namespace drive::physical
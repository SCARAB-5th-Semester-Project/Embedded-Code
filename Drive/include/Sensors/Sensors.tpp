#pragma once

#include "Sensors.hpp"

#include <algorithm>
#include <utility>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace drive::sensors {

template <typename Dev, Averageable Sample, std::size_t N, typename Reader>
    requires requires(Dev& d) {
        { Reader::read(d) } -> std::same_as<std::expected<Sample, esp_err_t>>;
    }
template <BlobStore Store>
std::expected<Sensor<Dev, Sample, N, Reader>, esp_err_t>
Sensor<Dev, Sample, N, Reader>::create(Dev&& dev, Store& store, CalibrationMode mode,
                                       Options opts) {
    Sensor s{std::move(dev)};

    if (mode == CalibrationMode::Calibrate) {
        if (esp_err_t err = s.calibrate(store, opts); err != ESP_OK)
            return std::unexpected(err);
    } else {
        auto loaded = loadOffset<Sample>(store, opts.key);
        if (loaded) {
            s.offset_ = *loaded;
            s.calibrated_ = true;
        } else if (loaded.error() != ESP_ERR_NVS_NOT_FOUND) {
            return std::unexpected(loaded.error());  // corrupt / wrong size / NVS failure
        }
        // NOT_FOUND: keep identity offset, calibrated() stays false.
    }
    return s;  // NRVO / implicit move
}

template <typename Dev, Averageable Sample, std::size_t N, typename Reader>
    requires requires(Dev& d) {
        { Reader::read(d) } -> std::same_as<std::expected<Sample, esp_err_t>>;
    }
esp_err_t Sensor<Dev, Sample, N, Reader>::update() {
    auto raw = Reader::read(dev_);
    if (!raw) return raw.error();
    buffer_.push(*raw - offset_);
    return ESP_OK;
}

template <typename Dev, Averageable Sample, std::size_t N, typename Reader>
    requires requires(Dev& d) {
        { Reader::read(d) } -> std::same_as<std::expected<Sample, esp_err_t>>;
    }
template <BlobStore Store>
esp_err_t Sensor<Dev, Sample, N, Reader>::calibrate(Store& store, const Options& opts) {
    if (opts.samples == 0) return ESP_ERR_INVALID_ARG;

    Calibrator<Sample> cal;
    const TickType_t delay = std::max<TickType_t>(1, pdMS_TO_TICKS(opts.interval.count()));

    for (std::size_t i = 0; i < opts.samples; ++i) {
        auto raw = Reader::read(dev_);
        if (!raw) return raw.error();   // abort: leave previous offset untouched
        cal.add(*raw);
        vTaskDelay(delay);
    }

    const Sample off = *cal.offset(opts.reference);
    if (esp_err_t err = saveOffset(store, opts.key, off); err != ESP_OK) return err;

    offset_ = off;
    calibrated_ = true;
    buffer_.clear();   // old samples used the old offset
    return ESP_OK;
}

template <typename Dev, Averageable Sample, std::size_t N, typename Reader>
    requires requires(Dev& d) {
        { Reader::read(d) } -> std::same_as<std::expected<Sample, esp_err_t>>;
    }
std::optional<Sample> Sensor<Dev, Sample, N, Reader>::average() const noexcept {
    if (buffer_.empty()) return std::nullopt;
    Sample sum{};
    for (std::size_t i = 0; i < buffer_.size(); ++i) sum = sum + buffer_[i];
    return sum / static_cast<float>(buffer_.size());
}

} // namespace drive::sensors

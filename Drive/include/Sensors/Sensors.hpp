#pragma once

#include <chrono>
#include <cstddef>
#include <expected>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

#include <esp_err.h>

#include "Calibration.hpp"
#include "config.hpp"
#include "Concepts.hpp"
#include "RingBuffer.hpp"



#include "LM75A.hpp"
#include "MPU6050.hpp"
#include "AS5600.hpp"

namespace drive::sensors {

enum class CalibrationMode {
    Load,       // read offset from the store (identity offset if none saved yet)
    Calibrate,  // sample now, compute offset, save it to the store
    Ignore,     // don't load or save
};

template <Averageable Sample>
struct CalibrationOptions {
    const char* key;                        // blob key in the store, e.g. "imu"
    Sample reference{};                     // what the sensor should read during calibration
    std::size_t samples = 64;               // readings averaged while calibrating
    std::chrono::milliseconds interval{10}; // delay between calibration readings
};

// What a level, motionless IMU should read: 1 g on Z, no rotation.
inline constexpr ImuSample kImuLevelReference{{0.f, 0.f, 1.f}, {0.f, 0.f, 0.f}};

// --- read policies: the only thing that differs between the three sensors ---

struct ThermometerReader {
    template <ThermometerDevice D>
    static std::expected<float, esp_err_t> read(D& d) { return d.read(); }
};

struct AccelerometerReader {
    template <AccelerometerDevice D>
    static std::expected<ImuSample, esp_err_t> read(D& d) { return d.read(); }
};

struct RpmReader {
    template <RPMMeterDevice D>
    static std::expected<float, esp_err_t> read(D& d) {
        return d.readRpm(config::timeouts::Clock::now());
    }
};

// Owns the device, a ring buffer of *calibrated* samples, and the offset.
template <typename Dev, Averageable Sample, std::size_t N, typename Reader>
    requires requires(Dev& d) {
        { Reader::read(d) } -> std::same_as<std::expected<Sample, esp_err_t>>;
    }
class Sensor {
public:
    using sample_type = Sample;
    using Options = CalibrationOptions<Sample>;

    // Calibrate mode blocks for roughly opts.samples * opts.interval.
    template <BlobStore Store>
    static std::expected<Sensor, esp_err_t> create(Dev&& dev, Store& store,
                                                   CalibrationMode mode, Options opts);

    Sensor(Sensor&&) noexcept = default;
    Sensor& operator=(Sensor&&) noexcept = default;
    Sensor(const Sensor&) = delete;
    Sensor& operator=(const Sensor&) = delete;

    // Take one reading, apply the offset, push into the ring buffer.
    esp_err_t update();

    // Re-run calibration at runtime (sensor must be at rest). Clears the buffer.
    template <BlobStore Store>
    esp_err_t calibrate(Store& store, const Options& opts);

    // --- reading ---
    [[nodiscard]] std::optional<Sample> latest() const {
        std::lock_guard<std::mutex> lock(*bufferMutex_);
        return buffer_.latest();
    }
    // When the newest sample was taken, nullopt if there is none. latest() keeps returning the last
    // value after the device stops answering, so anything safety-related has to check this too.
    [[nodiscard]] std::optional<config::timeouts::TimePoint> lastUpdate() const {
        std::lock_guard<std::mutex> lock(*bufferMutex_);
        if (buffer_.empty()) return std::nullopt;
        return lastUpdate_;
    }
    [[nodiscard]] const Sample& operator[](std::size_t age) const noexcept { return buffer_[age]; }
    [[nodiscard]] const RingBuffer<Sample, N>& buffer() const noexcept { return buffer_; }
    [[nodiscard]] std::size_t size() const {
        std::lock_guard<std::mutex> lock(*bufferMutex_);
        return buffer_.size();
    }
    [[nodiscard]] std::optional<Sample> average() const;

    [[nodiscard]] bool calibrated() const noexcept { return calibrated_; }
    [[nodiscard]] const Sample& offset() const noexcept { return offset_; }

private:
    explicit Sensor(Dev dev) : dev_(std::move(dev)) {}

    Dev dev_;
    RingBuffer<Sample, N> buffer_;
    std::unique_ptr<std::mutex> bufferMutex_ = std::make_unique<std::mutex>();
    config::timeouts::TimePoint lastUpdate_{}; // guarded by bufferMutex_
    Sample offset_{};
    bool calibrated_ = false;
};

// --- the three concrete sensors ---
template <ThermometerDevice Dev, std::size_t N = 32>
using Thermometer = Sensor<Dev, float, N, ThermometerReader>;

template <AccelerometerDevice Dev, std::size_t N = 64>
using Accelerometer = Sensor<Dev, ImuSample, N, AccelerometerReader>;

template <RPMMeterDevice Dev, std::size_t N = 32>
using RpmMeter = Sensor<Dev, float, N, RpmReader>;


} // namespace drive::sensors

#include "Sensors.tpp"
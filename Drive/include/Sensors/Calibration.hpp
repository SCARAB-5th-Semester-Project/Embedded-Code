#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <type_traits>

#include <esp_err.h>
#include <nvs.h>

#include "Concepts.hpp"

// Arithmetic for ImuSample lives in namespace drive (not drive::sensors) on
// purpose: ADL only finds operators in the namespace of the operand types.
namespace drive {

constexpr Vector3 operator+(Vector3 a, Vector3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
constexpr Vector3 operator-(Vector3 a, Vector3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
constexpr Vector3 operator/(Vector3 a, float s)   { return {a.x / s, a.y / s, a.z / s}; }

constexpr ImuSample operator+(const ImuSample& a, const ImuSample& b) {
    return {a.accel_g + b.accel_g, a.gyro_dps + b.gyro_dps};
}
constexpr ImuSample operator-(const ImuSample& a, const ImuSample& b) {
    return {a.accel_g - b.accel_g, a.gyro_dps - b.gyro_dps};
}
constexpr ImuSample operator/(const ImuSample& a, float s) {
    return {a.accel_g / s, a.gyro_dps / s};
}

} // namespace drive

namespace drive::sensors {

// Anything we can average and subtract: float, ImuSample, ...
template <typename T>
concept Averageable = std::default_initializable<T> && std::is_trivially_copyable_v<T> &&
                      requires(T a, T b, float f) {
                          { a + b } -> std::convertible_to<T>;
                          { a - b } -> std::convertible_to<T>;
                          { a / f } -> std::convertible_to<T>;
                      };

// Where calibration offsets live. NvsBlobStore for the ESP32, an in-memory
// map for host tests.
template <typename T>
concept BlobStore = requires(T s, const char* key,
                             std::span<const uint8_t> in, std::span<uint8_t> out) {
    { s.writeBlob(key, in) } -> std::same_as<esp_err_t>;
    { s.readBlob(key, out) } -> std::same_as<esp_err_t>;  // ESP_ERR_NVS_NOT_FOUND if missing
};

// Accumulates samples, produces offset = mean - expected reference.
template <Averageable S>
class Calibrator {
public:
    void add(const S& s) { sum_ = sum_ + s; ++n_; }
    [[nodiscard]] std::size_t count() const { return n_; }

    // reference = what the sensor *should* read right now (0 for gyro/RPM,
    // {0,0,1}g for a level accelerometer, a known temperature, ...)
    [[nodiscard]] std::optional<S> offset(const S& reference = S{}) const {
        if (n_ == 0) return std::nullopt;
        return (sum_ / static_cast<float>(n_)) - reference;
    }

private:
    S sum_{};
    std::size_t n_ = 0;
};

// ---- persistence ----------------------------------------------------------

namespace detail {
inline constexpr uint32_t kMagic = 0xCA11B001;

template <Averageable S>
struct Record {
    uint32_t magic;
    S offset;
};
} // namespace detail

template <BlobStore Store, Averageable S>
esp_err_t saveOffset(Store& store, const char* key, const S& offset) {
    detail::Record<S> rec{detail::kMagic, offset};
    return store.writeBlob(
        key, std::span<const uint8_t>{reinterpret_cast<const uint8_t*>(&rec), sizeof rec});
}

template <Averageable S, BlobStore Store>
std::expected<S, esp_err_t> loadOffset(Store& store, const char* key) {
    detail::Record<S> rec{};
    esp_err_t err = store.readBlob(
        key, std::span<uint8_t>{reinterpret_cast<uint8_t*>(&rec), sizeof rec});
    if (err != ESP_OK) return std::unexpected(err);
    if (rec.magic != detail::kMagic) return std::unexpected(ESP_ERR_INVALID_STATE);
    return rec.offset;
}

// ---- NVS-backed store (ESP32 has no EEPROM; NVS flash is the idiomatic spot)

// RAII wrapper around an nvs_handle_t. Requires nvs_flash_init() beforehand.
class NvsBlobStore {
public:
    static std::expected<NvsBlobStore, esp_err_t> create(const char* ns);

    NvsBlobStore(NvsBlobStore&& o) noexcept : handle_(o.handle_) { o.handle_ = 0; }
    NvsBlobStore& operator=(NvsBlobStore&& o) noexcept;
    NvsBlobStore(const NvsBlobStore&) = delete;
    NvsBlobStore& operator=(const NvsBlobStore&) = delete;
    ~NvsBlobStore();

    esp_err_t writeBlob(const char* key, std::span<const uint8_t> in);
    esp_err_t readBlob(const char* key, std::span<uint8_t> out);

private:
    explicit NvsBlobStore(nvs_handle_t h) : handle_(h) {}
    nvs_handle_t handle_ = 0;
};

static_assert(BlobStore<NvsBlobStore>);

} // namespace drive::sensors
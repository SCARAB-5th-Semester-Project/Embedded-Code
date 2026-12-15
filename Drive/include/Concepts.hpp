#pragma once

#include <concepts>
#include <cstdint>
#include <span>
#include <expected>
#include <type_traits>

#include "CommsTypes.hpp"


#include <esp_err.h>

#include "config.hpp"

namespace drive {

struct Vector3 {
    float x;
    float y;
    float z;
};

struct ImuSample {
    Vector3 accel_g;   // acceleration in g
    Vector3 gyro_dps;  // angular rate in degrees/second
};

// Anything that can read/write a register block: real I2C device,
// in-memory fake for host tests, UART bridge, ...
// Used as a concept to constrain template parameters
template <typename T>
concept RegisterDevice = requires(T d,
                                  uint8_t reg,
                                  std::span<const uint8_t> in,
                                  std::span<uint8_t> out) {
    { d.writeRegisters(reg, in) } -> std::same_as<esp_err_t>;
    { d.readRegisters(reg, out) } -> std::same_as<esp_err_t>;
};

template <typename T>
concept ThermometerDevice = requires(T d) {
                {d.read()} ->  std::same_as<std::expected<float, esp_err_t>>;
};

template <typename T>
concept AccelerometerDevice = requires(T d) {
                {d.read()} -> std::same_as<std::expected<ImuSample, esp_err_t>>;
};

template <typename T>
concept RPMMeterDevice = requires(T d,
                                config::timeouts::Clock::time_point now) {
                {d.readRpm(now)} -> std::same_as<std::expected<float, esp_err_t>>;
};


template <class M>
concept CommsMessage =
    std::is_trivially_copyable_v<M> && std::is_standard_layout_v<M> &&
    sizeof(M) <= comms::kMaxPayload &&
    requires {
        { M::kType } -> std::convertible_to<std::uint8_t>;
        { M::kPrio } -> std::convertible_to<comms::Prio>;
    };

// One call moves exactly one whole packet (framing/fragmentation is the transport's job).
template <class T>
concept CommsTransport =
    requires(T t, std::span<const std::byte> tx, std::span<std::byte> rx) {
        { t.send(tx) } -> std::same_as<bool>;
        { t.receive(rx) } -> std::same_as<std::size_t>;  // 0 = nothing pending
    };

// Handlers implement on(msg, header) only for the messages they care about.
template <class H, class M>
concept HandlesMessage = requires(H& h, const M& m, const comms::Header& hdr) { h.on(m, hdr); };

template <class H>
concept HandlesLinkLost = requires(H& h) { h.onLinkLost(); };

template <class H>
concept HandlesLinkRestored = requires(H& h) { h.onLinkRestored(); };



} // namespace drive::physical
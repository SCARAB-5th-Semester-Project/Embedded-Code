#pragma once
// Shared by BOTH MCUs. Add new messages here and append them to `Messages`.
#include <cstdint>
#include <stdfloat>

#include "comms/MessageSet.hpp"

namespace drive::comms::msg {

enum class Type : std::uint8_t {
    SetSpeed = 1, Error = 2, Heartbeat = 3,
    SensorMotor = 16, SensorImu = 17,
};

// main -> drive, ~100 Hz. Sign = direction, magnitude = speed.
struct SetSpeed {
    static constexpr std::uint8_t kType = static_cast<std::uint8_t>(Type::SetSpeed);
    static constexpr Prio kPrio = Prio::Normal;
    std::float32_t speed;
};

// both directions. Mirrors DriveStatus (health/limit/faults bitmask of DriveFault).
struct ErrorMsg {
    static constexpr std::uint8_t kType = static_cast<std::uint8_t>(Type::Error);
    static constexpr Prio kPrio = Prio::Critical;
    std::uint32_t faults;
    float limit;
    std::uint8_t health;  // DriveHealth
    std::uint8_t reserved[3]{};
};

// main -> drive. Liveness + protocol version check.
struct Heartbeat {
    static constexpr std::uint8_t kType = static_cast<std::uint8_t>(Type::Heartbeat);
    static constexpr Prio kPrio = Prio::Normal;
    static constexpr std::uint8_t kProtocolVersion = 1;
    std::uint32_t uptimeMs;
    std::uint8_t protocolVersion{kProtocolVersion};
    std::uint8_t reserved[3]{};
};

// drive -> main
struct SensorMotor {
    static constexpr std::uint8_t kType = static_cast<std::uint8_t>(Type::SensorMotor);
    static constexpr Prio kPrio = Prio::BestEffort;
    float rpm, currentA, tempC;
    std::uint8_t motor;
    std::uint8_t reserved[3]{};
};

struct SensorImu {
    static constexpr std::uint8_t kType = static_cast<std::uint8_t>(Type::SensorImu);
    static constexpr Prio kPrio = Prio::BestEffort;
    float accel[3];
    float gyro[3];
};

}  // namespace drive::comms::msg

namespace drive::comms {
using Messages = MessageSet<msg::SetSpeed, msg::ErrorMsg, msg::Heartbeat, msg::SensorMotor, msg::SensorImu>;
}
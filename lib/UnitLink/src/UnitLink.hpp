#pragma once
// Coordination between units, without any hardware, so it can be tested on a PC.
// Every unit drives ONE track. The master sends the motion, each unit works out its own speed.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace unitlink {

constexpr uint8_t MAGIC = 0x5C;
constexpr uint8_t VERSION = 1;
constexpr uint32_t SEND_INTERVAL_MS = 20;    // master: 50 commands a second
constexpr uint32_t STATUS_INTERVAL_MS = 200; // slaves: 5 reports a second
constexpr uint32_t INPUT_DELAY_MS = 20;      // everyone acts this long after sending
constexpr uint32_t LOSS_TIMEOUT_MS = 150;    // this long without a command: stop
constexpr uint32_t OFFSET_WINDOW_MS = 1000;

enum class Type : uint8_t { Command = 1, Status = 2 };

// Sent as raw bytes. Both ends are ESP32s, so the byte order is the same.
struct __attribute__((packed)) Command {
    uint8_t magic, version;
    Type type;
    uint8_t group;        // only units of the same group listen to each other
    uint16_t sequence;
    uint32_t sentMs;      // master's clock
    uint32_t executeAtMs; // master's clock
    int16_t forward;      // -1000..1000
    int16_t turn;         // -1000..1000, positive = left
    uint8_t enabled;      // 0: the master has no radio signal, or is calibrating
};

struct __attribute__((packed)) Status {
    uint8_t magic, version;
    Type type;
    uint8_t group;
    uint8_t isLeft;
    uint8_t driveState;
    uint8_t linked;
    uint16_t lastSequence;
    uint16_t lost;
};

template <typename Message>
bool decode(const uint8_t* data, size_t length, Type type, uint8_t group, Message& out) {
    if (data == nullptr || length != sizeof(Message)) return false;
    std::memcpy(&out, data, sizeof(Message));
    return out.magic == MAGIC && out.version == VERSION && out.type == type && out.group == group;
}

inline float clampUnit(float x) {
    if (!std::isfinite(x)) return 0.0f;
    return x > 1.0f ? 1.0f : x < -1.0f ? -1.0f : x;
}
inline int16_t pack(float x) { return static_cast<int16_t>(std::lround(clampUnit(x) * 1000.0f)); }
inline float unpack(int16_t x) { return clampUnit(x / 1000.0f); }

// Left: v - w, right: v + w. Too much is scaled down by the same factor on both sides,
// which every unit can work out alone, so the turn keeps its shape.
inline float trackSpeed(float forward, float turn, bool isLeft) {
    const float sum = std::fabs(forward) + std::fabs(turn);
    const float scale = sum > 1.0f ? 1.0f / sum : 1.0f;
    return (isLeft ? forward - turn : forward + turn) * scale;
}

// Is a newer than b? Works across the 32 bit wrap around.
inline bool after(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) > 0; }

// How far this unit's clock is ahead of the master's. The smallest difference seen recently is
// the message that travelled fastest. It still contains that travel time.
class ClockOffset {
public:
    void add(uint32_t localMs, uint32_t masterMs) {
        const uint32_t difference = localMs - masterMs;
        if (!valid_) {
            current_ = previous_ = difference;
            windowStart_ = localMs;
            valid_ = true;
        } else if (localMs - windowStart_ >= OFFSET_WINDOW_MS) {
            previous_ = current_;
            current_ = difference;
            windowStart_ = localMs;
        } else if (after(current_, difference)) {
            current_ = difference;
        }
    }
    uint32_t toLocal(uint32_t masterMs) const {
        return masterMs + (after(previous_, current_) ? current_ : previous_);
    }
    void reset() { valid_ = false; }
private:
    bool valid_ = false;
    uint32_t current_ = 0, previous_ = 0, windowStart_ = 0;
};

// Takes commands in, hands the motion out when it is due.
class Follower {
public:
    // `isMaster`: the command is our own, so the clocks are the same.
    void accept(const Command& command, uint32_t now, bool isMaster) {
        expire(now);
        if (linked_) {
            const int16_t step = static_cast<int16_t>(command.sequence - sequence_);
            if (step <= 0) return; // old or repeated
            lost_ += static_cast<uint16_t>(step - 1);
        }
        linked_ = true;
        sequence_ = command.sequence;
        heardMs_ = now;
        if (!isMaster) offset_.add(now, command.sentMs);

        if (count_ == SIZE) pop();
        Entry& entry = queue_[(head_ + count_++) % SIZE];
        entry.dueMs = isMaster ? command.executeAtMs : offset_.toLocal(command.executeAtMs);
        entry.forward = unpack(command.forward);
        entry.turn = unpack(command.turn);
        entry.enabled = command.enabled != 0;
    }

    struct Motion { bool active; float forward; float turn; };

    // active = false: stop (nothing heard, or the master says so).
    Motion update(uint32_t now) {
        expire(now);
        while (count_ > 0 && !after(queue_[head_].dueMs, now)) {
            const Entry& entry = queue_[head_];
            motion_ = {entry.enabled, entry.forward, entry.turn};
            pop();
        }
        return motion_;
    }

    bool linked(uint32_t now) { expire(now); return linked_; }
    uint16_t lastSequence() const { return sequence_; }
    uint16_t lost() const { return lost_; }

private:
    static constexpr size_t SIZE = 8;
    struct Entry { uint32_t dueMs; float forward, turn; bool enabled; };

    void pop() { head_ = (head_ + 1) % SIZE; --count_; }
    void expire(uint32_t now) {
        if (linked_ && now - heardMs_ > LOSS_TIMEOUT_MS) {
            linked_ = false; // the next command may start from any number, the master may have rebooted
            count_ = 0;
            motion_ = {false, 0.0f, 0.0f};
            offset_.reset();
        }
    }

    Entry queue_[SIZE] = {};
    size_t head_ = 0, count_ = 0;
    ClockOffset offset_;
    Motion motion_ = {false, 0.0f, 0.0f};
    uint32_t heardMs_ = 0;
    uint16_t sequence_ = 0, lost_ = 0;
    bool linked_ = false;
};

} // namespace unitlink

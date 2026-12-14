#pragma once

#include <array>
#include <cstddef>
#include <optional>

namespace drive {

// Fixed-capacity overwrite-oldest ring buffer. No heap, no exceptions.
// Not thread-safe: one writer (the sensor's update()), readers must be
// on the same task or guard it externally.
template <typename T, std::size_t N>
    requires(N > 0)
class RingBuffer {
public:
    static constexpr std::size_t capacity() noexcept { return N; }

    void push(const T& v) noexcept {
        data_[head_] = v;
        head_ = (head_ + 1) % N;
        if (size_ < N) ++size_;
    }

    void clear() noexcept { head_ = 0; size_ = 0; }

    [[nodiscard]] std::size_t size() const noexcept { return size_; }
    [[nodiscard]] bool empty() const noexcept { return size_ == 0; }
    [[nodiscard]] bool full() const noexcept { return size_ == N; }

    // age 0 = newest, age 1 = the one before, ... (precondition: age < size())
    [[nodiscard]] const T& operator[](std::size_t age) const noexcept {
        return data_[(head_ + N - 1 - age) % N];
    }

    [[nodiscard]] std::optional<T> latest() const noexcept {
        if (empty()) return std::nullopt;
        return (*this)[0];
    }

private:
    std::array<T, N> data_{};
    std::size_t head_ = 0;
    std::size_t size_ = 0;
};

} // namespace drive
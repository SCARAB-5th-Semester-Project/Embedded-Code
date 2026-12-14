#pragma once
#include <array>
#include <cstring>
#include <span>

#include "concepts.hpp"
#include "CommsTypes.hpp"

namespace drive::comms {

enum class DispatchResult { Handled, Unknown, BadSize };

namespace detail {
template <class... Ms>
consteval bool uniqueTypes() {
    constexpr std::array<std::uint8_t, sizeof...(Ms)> t{static_cast<std::uint8_t>(Ms::kType)...};
    for (std::size_t i = 0; i < t.size(); ++i)
        for (std::size_t j = i + 1; j < t.size(); ++j)
            if (t[i] == t[j]) return false;
    return true;
}
}  // namespace detail

template <CommsMessage... Ms>
struct MessageSet {
    static_assert(sizeof...(Ms) > 0, "MessageSet needs at least one message");
    static_assert(detail::uniqueTypes<Ms...>(), "duplicate kType in MessageSet");

    // Compile-time fold over the set; messages the handler has no on() for are decoded
    // as "known" but ignored.
    template <class H>
    static DispatchResult dispatch(H& handler, const Header& hdr, std::span<const std::byte> payload) {
        DispatchResult res = DispatchResult::Unknown;
        (void)((hdr.type == Ms::kType ? (res = tryOne<Ms>(handler, hdr, payload), true) : false) || ...);
        return res;
    }

private:
    template <CommsMessage M, class H>
    static DispatchResult tryOne(H& handler, const Header& hdr, std::span<const std::byte> payload) {
        if (payload.size() != sizeof(M)) return DispatchResult::BadSize;
        if constexpr (HandlesMessage<H, M>) {
            M m;
            std::memcpy(&m, payload.data(), sizeof(M));
            handler.on(m, hdr);
        }
        return DispatchResult::Handled;
    }
};

}  // namespace drive::comms
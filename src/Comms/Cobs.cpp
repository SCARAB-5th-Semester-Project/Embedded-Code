#include "Cobs.hpp"

#include <cstdint>
#include <cstring>

namespace drive::comms {

std::size_t cobsEncode(std::span<const std::byte> in, std::span<std::byte> out) noexcept {
    if (out.size() < cobsMaxEncoded(in.size())) return 0;
    std::size_t codeIdx = 0, w = 1;
    std::uint8_t code = 1;
    for (const std::byte b : in) {
        if (b == std::byte{0}) {
            out[codeIdx] = std::byte{code};
            codeIdx = w++;
            code = 1;
        } else {
            out[w++] = b;
            if (++code == 0xFF) {
                out[codeIdx] = std::byte{code};
                codeIdx = w++;
                code = 1;
            }
        }
    }
    out[codeIdx] = std::byte{code};
    return w;
}

std::size_t cobsDecode(std::span<const std::byte> in, std::span<std::byte> out) noexcept {
    std::size_t r = 0, w = 0;
    while (r < in.size()) {
        const auto code = static_cast<std::uint8_t>(in[r++]);
        if (code == 0) return 0;
        const std::size_t n = code - 1u;
        if (r + n > in.size() || w + n > out.size()) return 0;
        if (n) std::memcpy(out.data() + w, in.data() + r, n);
        r += n;
        w += n;
        if (code != 0xFF && r < in.size()) {
            if (w >= out.size()) return 0;
            out[w++] = std::byte{0};
        }
    }
    return w;
}

}  // namespace drive::comms
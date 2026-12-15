#include "UartComm.hpp"

namespace drive::comms {

UartComm::UartComm(const UartConfig& cfg) : port_(cfg.port) {
    uart_config_t uc{};
    uc.baud_rate = cfg.baud;
    uc.data_bits = UART_DATA_8_BITS;
    uc.parity = UART_PARITY_DISABLE;
    uc.stop_bits = UART_STOP_BITS_1;
    uc.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uc.source_clk = UART_SCLK_DEFAULT;

    ok_ = uart_param_config(port_, &uc) == ESP_OK &&
          uart_set_pin(port_, cfg.txPin, cfg.rxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK &&
          uart_driver_install(port_, cfg.rxBufferBytes, cfg.txBufferBytes, 0, nullptr, 0) == ESP_OK;
}

UartComm::~UartComm() {
    if (ok_) uart_driver_delete(port_);
}

bool UartComm::send(std::span<const std::byte> packet) {
    if (!ok_) return false;
    std::array<std::byte, kMaxFrame + 1> enc;
    const std::size_t n = cobsEncode(packet, enc);
    if (n == 0) return false;
    enc[n] = std::byte{0};  // delimiter
    const std::size_t total = n + 1;
    return uart_write_bytes(port_, enc.data(), total) == static_cast<int>(total);
}

std::size_t UartComm::receive(std::span<std::byte> out) {
    if (!ok_) return 0;
    for (;;) {
        if (chunkPos_ == chunkLen_) {
            const int n = uart_read_bytes(port_, chunk_.data(), chunk_.size(), 0);
            if (n <= 0) return 0;
            chunkPos_ = 0;
            chunkLen_ = static_cast<std::size_t>(n);
        }
        const std::uint8_t b = chunk_[chunkPos_++];
        if (b != 0) {
            if (frameLen_ < frame_.size()) frame_[frameLen_++] = std::byte{b};
            else overflow_ = true;  // too long: discard until next delimiter
            continue;
        }
        // delimiter
        std::size_t n = 0;
        if (!overflow_ && frameLen_ > 0) n = cobsDecode({frame_.data(), frameLen_}, out);
        frameLen_ = 0;
        overflow_ = false;
        if (n != 0) return n;  // else: empty/garbled frame, keep scanning
    }
}

}  // namespace drive::comms
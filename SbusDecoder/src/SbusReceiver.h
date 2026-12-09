// SbusReceiver.h - ESP-IDF glue: reads a real RX8R on a UART RX pin, parses the bytes and
// feeds the decoder. Only compiled on ESP-IDF builds (ESP_PLATFORM), so the PC tests skip it.
//
//   auto rc = sbus::Receiver::create(UART_NUM_1, GPIO_NUM_x);   // the receiver, or an error
//   if (!rc) { ... rc.error() is the esp_err_t ... }
//   every few ms:  rc->update();  then  rc->decoder.axis(1), rc->decoder.on(3), rc->connected() ...
#pragma once
#ifdef ESP_PLATFORM
#include <cstdint>
#include <expected>
#include <utility>

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_err.h>
#include <esp_timer.h>

#include "SbusDecoder.h"
#include "SbusParser.h"

namespace sbus {

class Receiver {
 public:
  // SBUS = 100000 baud, 8 data bits, even parity, 2 stop bits, inverted signal.
  // invert = true lets the ESP32 UART undo the inversion in hardware (a level shifter does not invert).
  static std::expected<Receiver, esp_err_t> create(uart_port_t port, gpio_num_t rxPin,
                                                   bool invert = true,
                                                   const DecoderConfig &cfg = DecoderConfig()) {
    uart_config_t uc{};
    uc.baud_rate  = 100000;
    uc.data_bits  = UART_DATA_8_BITS;
    uc.parity     = UART_PARITY_EVEN;
    uc.stop_bits  = UART_STOP_BITS_2;
    uc.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    uc.source_clk = UART_SCLK_DEFAULT;

    esp_err_t e = uart_param_config(port, &uc);
    if (e == ESP_OK) e = uart_set_pin(port, UART_PIN_NO_CHANGE, rxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (e == ESP_OK) e = uart_driver_install(port, kRxBufferBytes, 0, 0, nullptr, 0);
    if (e != ESP_OK) return std::unexpected(e);

    if (invert) {
      e = uart_set_line_inverse(port, UART_SIGNAL_RXD_INV);
      if (e != ESP_OK) {
        uart_driver_delete(port);
        return std::unexpected(e);
      }
    }
    return Receiver(port, cfg);
  }

  Receiver(const Receiver &) = delete;
  Receiver &operator=(const Receiver &) = delete;
  Receiver &operator=(Receiver &&) = delete;
  Receiver(Receiver &&o) noexcept
      : decoder(o.decoder), port_(o.port_), owns_(std::exchange(o.owns_, false)), parser_(o.parser_) {}
  ~Receiver() {
    if (owns_) uart_driver_delete(port_);
  }

  // Call often (every few ms). Never blocks: reads whatever bytes arrived since the last call.
  // Returns true if at least one new good frame was accepted.
  bool update() {
    uint8_t buf[64];
    bool got = false;
    const uint32_t now = nowMs();
    for (;;) {
      const int n = uart_read_bytes(port_, buf, sizeof buf, 0);
      if (n <= 0) break;
      for (int i = 0; i < n; i++) {
        tail_[tailPos_] = buf[i];                       // keep the last bytes for the live view
        tailPos_ = (tailPos_ + 1) % kFrameSize;
        bytesTotal_++;
        if (parser_.feed(buf[i]) && decoder.push(parser_.frame(), now)) got = true;
      }
      if (n < static_cast<int>(sizeof buf)) break;
    }
    return got;
  }

  bool connected() const { return decoder.connected(nowMs()); }
  const Frame &lastFrame() const { return parser_.frame(); }
  const Parser &parser() const { return parser_; }

  // Raw view for debugging: every byte that arrived on the pin, and the last 25 of them in order.
  uint32_t bytesReceived() const { return bytesTotal_; }
  void lastBytes(uint8_t out[kFrameSize]) const {
    for (size_t i = 0; i < kFrameSize; i++) out[i] = tail_[(tailPos_ + i) % kFrameSize];
  }

  Decoder decoder;

 private:
  static constexpr int kRxBufferBytes = 256;  // the IDF UART driver wants more than the 128-byte hardware FIFO

  static uint32_t nowMs() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

  Receiver(uart_port_t port, const DecoderConfig &cfg) : decoder(cfg), port_(port) {}

  uart_port_t port_;
  bool owns_ = true;
  Parser parser_;
  uint8_t tail_[kFrameSize] = {0};
  size_t tailPos_ = 0;
  uint32_t bytesTotal_ = 0;
};

}  // namespace sbus
#endif  // ESP_PLATFORM

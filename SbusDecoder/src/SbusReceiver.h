// SbusReceiver.h - Arduino/ESP32 convenience class: reads a real RX8R on a UART pin,
// parses the bytes and feeds the decoder. Only compiled on Arduino-style builds.
//
//   sbus::Receiver rc(Serial1, D2);
//   setup(): rc.begin();
//   loop():  rc.update();  then  rc.decoder.axis(1), rc.decoder.on(3), rc.connected() ...
#pragma once
#ifdef ARDUINO
#include <Arduino.h>
#include "SbusParser.h"
#include "SbusDecoder.h"

namespace sbus {

class Receiver {
 public:
  Receiver(HardwareSerial &port, int rxPin, bool invert = true,
           const DecoderConfig &cfg = DecoderConfig())
      : decoder(cfg), port_(port), rxPin_(rxPin), invert_(invert) {}

  void begin() {
    // SBUS = 100000 baud, 8 data bits, even parity, 2 stop bits, inverted signal.
#if defined(ARDUINO_ARCH_ESP32)
    port_.begin(100000, SERIAL_8E2, rxPin_, -1, invert_);   // ESP32 inverts in hardware
#else
    port_.begin(100000, SERIAL_8E2);                         // needs an external inverter
#endif
  }

  // Call often (every loop). Returns true if at least one new good frame was accepted.
  bool update() {
    bool got = false;
    while (port_.available()) {
      if (parser_.feed((uint8_t)port_.read())) {
        if (decoder.push(parser_.frame(), millis())) got = true;
      }
    }
    return got;
  }

  bool connected() const { return decoder.connected(millis()); }
  const Frame &lastFrame() const { return parser_.frame(); }
  const Parser &parser() const { return parser_; }

  Decoder decoder;

 private:
  HardwareSerial &port_;
  int  rxPin_;
  bool invert_;
  Parser parser_;
};

}  // namespace sbus
#endif  // ARDUINO

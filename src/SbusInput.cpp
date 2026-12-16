#include "SbusInput.h"

namespace {

sbus::DecoderConfig makeReceiverDecoderConfig() {
    sbus::DecoderConfig config;
    config.validateMask = 0x0007; // Validate the mapped CH1-CH3; unused channels can be noisy.
    return config;
}

} // namespace

SbusInput::SbusInput()
    : decoder(makeReceiverDecoderConfig()) {}

bool SbusInput::begin(int rxPin) {
    if (rxPin < 0 || rxPin > 48) {
        return false;
    }

    if (uart.setRxBufferSize(512) == 0) {
        return false;
    }

    uart.begin(100000, SERIAL_8E2, rxPin, -1, true);
    started = true;
    return true;
}

bool SbusInput::update() {
    if (!started) {
        return false;
    }

    bool acceptedFrame = false;
    while (uart.available() > 0) {
        const int byte = uart.read();
        if (byte >= 0 && parser.feed(static_cast<uint8_t>(byte))) {
            acceptedFrame =
                decoder.push(parser.frame(), millis()) || acceptedFrame;
        }
    }
    return acceptedFrame;
}

bool SbusInput::connected() const {
    return started && decoder.connected(millis());
}

float SbusInput::axis(int channel) const {
    return decoder.axis(channel);
}

bool SbusInput::on(int channel) const {
    return decoder.on(channel);
}

uint16_t SbusInput::raw(int channel) const {
    return decoder.raw(channel);
}

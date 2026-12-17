#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>

#include "SbusDecoder.h"
#include "SbusParser.h"

class SbusInput {
public:
    SbusInput();

    bool begin(int rxPin);
    bool update();
    bool connected() const;

    float axis(int channel) const;
    bool on(int channel) const;
    uint16_t raw(int channel) const;

    // Counters since boot, to tell a wiring problem from a radio that is off
    uint32_t bytesReceived() const { return bytes; } // anything at all, also noise
    uint32_t framesReceived() const { return parser.framesParsed(); } // valid frames from the receiver
    uint32_t framesAccepted() const { return decoder.framesAccepted(); } // ...that carried live stick data

private:
    HardwareSerial uart{1};
    sbus::Parser parser;
    sbus::Decoder decoder;
    bool started = false;
    uint32_t bytes = 0;
};

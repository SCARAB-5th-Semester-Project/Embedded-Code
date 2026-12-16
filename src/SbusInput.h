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

private:
    HardwareSerial uart{1};
    sbus::Parser parser;
    sbus::Decoder decoder;
    bool started = false;
};

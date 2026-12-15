#pragma once

#include <Arduino.h>
#include <RTClib.h>

class DS3231 {
public:
    bool begin(uint8_t sdaPin = 8, uint8_t sclPin = 9);
    bool getTimestamp(char* buffer, size_t bufferSize);

private:
    RTC_DS3231 rtc;
};

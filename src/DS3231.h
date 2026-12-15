#pragma once

#include <Arduino.h>
#include <RTClib.h>

class DS3231 {
public:
    bool begin();
    bool getTimestamp(char* buffer, size_t bufferSize);

private:
    RTC_DS3231 rtc;
};

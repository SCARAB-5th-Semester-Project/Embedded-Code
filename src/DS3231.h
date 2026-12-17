#pragma once

#include <Arduino.h>
#include <RTClib.h>
#include <ctime>

class DS3231 {
public:
    bool begin();
    void set(const tm& time); // local time
    bool lostPower() const { return lostPower_; } // at boot: the time was gone
    bool getTimestamp(char* buffer, size_t bufferSize);

private:
    RTC_DS3231 rtc;
    bool lostPower_ = false;
};

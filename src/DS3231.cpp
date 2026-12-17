#include "DS3231.h"

#include "SharedI2C.h"

#include <cstdio>

bool DS3231::begin() {
    if (!SharedI2C::beginC()) {
        return false;
    }

    if (!rtc.begin(&SharedI2C::busC())) {
        return false;
    }

    lostPower_ = rtc.lostPower();
    if (lostPower_) {
        rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }

    return true;
}

void DS3231::set(const tm& time) {
    rtc.adjust(DateTime(time.tm_year + 1900, time.tm_mon + 1, time.tm_mday,
                        time.tm_hour, time.tm_min, time.tm_sec));
}

bool DS3231::getTimestamp(char* buffer, size_t bufferSize) {
    if (buffer == nullptr || bufferSize < 20) {
        return false;
    }

    const DateTime now = rtc.now();
    const int length = std::snprintf(
        buffer,
        bufferSize,
        "%04d-%02d-%02d %02d:%02d:%02d",
        now.year(),
        now.month(),
        now.day(),
        now.hour(),
        now.minute(),
        now.second());

    return length == 19;
}

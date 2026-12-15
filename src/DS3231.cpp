#include "DS3231.h"

#include "SharedI2C.h"

#include <cstdio>

bool DS3231::begin() {
    if (!SharedI2C::beginA()) {
        return false;
    }

    if (!rtc.begin(&SharedI2C::busA())) {
        return false;
    }

    if (rtc.lostPower()) {
        rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }

    return true;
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

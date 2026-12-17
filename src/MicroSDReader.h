#pragma once

#include "DS3231.h"

class MicroSDReader {
public:
    bool initialise();
    bool createDirectory(const char* filePath);
    bool createFile(const char* filePath);
    void deleteFile(const char* filePath);
    void readFromFile(const char* filePath);
    bool writeToFile(const char* data, const char* filePath);

private:
    // Date and time, or the time since boot ("+12.345s") when there is no working clock
    void makeTimestamp(char* buffer, size_t bufferSize);

    DS3231 rtc;
    bool rtcReady = false;
};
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
    DS3231 rtc;
};
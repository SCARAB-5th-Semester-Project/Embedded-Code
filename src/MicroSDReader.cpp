#include "MicroSDReader.h"
#include "Monitor.h"

#include <SPI.h>
#include <SD.h>
#include <cstdio>
#include <cstring>

#define SCK_PIN 12
#define MISO_PIN 13
#define MOSI_PIN 11
#define SD_CS_PIN 10


bool MicroSDReader::initialise() {
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SD_CS_PIN);

    if (!SD.begin(SD_CS_PIN)) {
        Monitor.println("Card Mount Failed");
        return false;
    }

    rtcReady = rtc.begin();
    if (!rtcReady) {
        Monitor.println("DS3231 not found: SD logs use the time since boot instead");
    }

    return true;
}

void MicroSDReader::makeTimestamp(char* buffer, size_t bufferSize) {
    if (rtcReady && rtc.getTimestamp(buffer, bufferSize)) {
        return;
    }
    const uint32_t now = millis();
    std::snprintf(buffer, bufferSize, "+%lu.%03lus",
                  static_cast<unsigned long>(now / 1000),
                  static_cast<unsigned long>(now % 1000));
}

bool MicroSDReader::createDirectory(const char* filePath) {
    if (filePath == nullptr) {
        return false;
    }

    if (SD.exists(filePath)) {
        return true;
    }

    if (!SD.mkdir(filePath)) {
        Monitor.println(String("Failed to create directory: ") + filePath);
        return false;
    }
    return true;
}


bool MicroSDReader::createFile(const char* filePath) {
    if (filePath == nullptr) {
        return false;
    }

    if (SD.exists(filePath)) {
        return true;
    }

    File file = SD.open(filePath, FILE_WRITE);
    if (!file) {
        Monitor.println(String("Failed to create file: ") + filePath);
        return false;
    }
    file.close();
    return true;
}

void MicroSDReader::deleteFile(const char* filePath) {

    if(!SD.exists(filePath)) {
        Monitor.println(String(filePath) + "Does not exist");
        return;
    }

    SD.remove(filePath);

}

void MicroSDReader::readFromFile(const char* filePath) {
    
    if(!SD.exists(filePath)) {
        Monitor.println("File does not exist");
        return;
    }

    File file = SD.open(filePath);
    if(file) {
        while(file.available()) {
            Monitor.live.write(static_cast<uint8_t>(file.read()));
        }
        file.close();
    }

}

bool MicroSDReader::writeToFile(const char* data, const char* filePath) {
    if (data == nullptr || filePath == nullptr || !SD.exists(filePath)) {
        Monitor.println("Invalid data or log file does not exist");
        return false;
    }

    char timestamp[20];
    makeTimestamp(timestamp, sizeof(timestamp));

    File file = SD.open(filePath, FILE_APPEND);
    if (!file) {
        Monitor.println("Failed to open log file");
        return false;
    }

    const bool success =
        file.print(timestamp) == std::strlen(timestamp) &&
        file.print(", ") == 2 &&
        file.print(data) == std::strlen(data) &&
        file.println() > 0;
    file.close();
    return success;
}


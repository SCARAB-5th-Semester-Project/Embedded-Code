#include "MicroSDReader.h"

#include <SPI.h>
#include <SD.h>
#include <cstring>

#define SCK_PIN 12
#define MISO_PIN 13
#define MOSI_PIN 11
#define SD_CS_PIN 10


bool MicroSDReader::initialise() {
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SD_CS_PIN);

    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("Card Mount Failed");
        return false;
    }

    if (!rtc.begin()) {
        Serial.println("DS3231 initialization failed");
        return false;
    }

    return true;
}

bool MicroSDReader::createDirectory(const char* filePath) {
    if (filePath == nullptr) {
        return false;
    }

    if (SD.exists(filePath)) {
        return true;
    }

    if (!SD.mkdir(filePath)) {
        Serial.println(String("Failed to create directory: ") + filePath);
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
        Serial.println(String("Failed to create file: ") + filePath);
        return false;
    }
    file.close();
    return true;
}

void MicroSDReader::deleteFile(const char* filePath) {

    if(!SD.exists(filePath)) {
        Serial.println(String(filePath) + "Does not exist");
        return;
    }

    SD.remove(filePath);

}

void MicroSDReader::readFromFile(const char* filePath) {
    
    if(!SD.exists(filePath)) {
        Serial.println("File does not exist");
        return;
    }

    File file = SD.open(filePath);
    if(file) {
        while(file.available()) {
            Serial.write(file.read());
        }
        file.close();
    }

}

bool MicroSDReader::writeToFile(const char* data, const char* filePath) {
    if (data == nullptr || filePath == nullptr || !SD.exists(filePath)) {
        Serial.println("Invalid data or log file does not exist");
        return false;
    }

    char timestamp[20];
    if (!rtc.getTimestamp(timestamp, sizeof(timestamp))) {
        Serial.println("Failed to read DS3231 time");
        return false;
    }

    File file = SD.open(filePath, FILE_APPEND);
    if (!file) {
        Serial.println("Failed to open log file");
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


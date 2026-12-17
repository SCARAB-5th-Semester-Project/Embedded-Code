#include "LoggerService.h"
#include "Monitor.h"

#include <cstdio>

bool LoggerService::begin() {
    if (queue != nullptr || taskHandle != nullptr) {
        return true;
    }

    if (!reader.initialise() ||
        !reader.createDirectory("/logger") ||
        !reader.createFile("/logger/logs.txt") ||
        !reader.createDirectory("/sensorData") ||
        !reader.createFile("/sensorData/data.txt")) {
        return false;
    }

    LoggerService::synchroniseClock();

    queue = xQueueCreate(10, sizeof(LogMessage));
    if (queue == nullptr) {
        Monitor.println("Failed to create log queue");
        return false;
    }

    if (xTaskCreate(taskEntry, "Logger", 4096, this, 1, &taskHandle) != pdPASS) {
        Monitor.println("Failed to create logger task");
        vQueueDelete(queue);
        queue = nullptr;
        return false;
    }

    return true;
}

bool LoggerService::enqueueLogMessage(
    const char* data, const char* filePath) {
    if (queue == nullptr || data == nullptr || filePath == nullptr) {
        Monitor.println("Cannot enqueue log message: logger not started or invalid input");
        return false;
    }

    LogMessage message{};
    const int dataLength = std::snprintf(message.data, sizeof(message.data), "%s", data);
    const int pathLength = std::snprintf(message.filePath, sizeof(message.filePath), "%s", filePath);
    if (dataLength < 0 || static_cast<size_t>(dataLength) >= sizeof(message.data) ||
        pathLength < 0 || static_cast<size_t>(pathLength) >= sizeof(message.filePath)) {
        Monitor.println("Log message exceeds queue record capacity");
        return false;
    }

    if (xQueueSend(queue, &message, 0) != pdPASS) {
        Monitor.println("Log queue full; message dropped");
        return false;
    }
    return true;
}

void LoggerService::taskEntry(void* parameter) {
    static_cast<LoggerService*>(parameter)->taskLoop();
}

void LoggerService::taskLoop() {
    LogMessage message{};
    for (;;) {
        if (xQueueReceive(queue, &message, portMAX_DELAY) == pdPASS) {
            logEvent(message);
        }
    }
}

void LoggerService::logEvent(const LogMessage& message) {
    if (!reader.writeToFile(message.data, message.filePath)) {
        Monitor.println("Failed to write log entry to SD card");
    }
}

void LoggerService::synchroniseClock() {

}


#pragma once

#include <Arduino.h>
#include "MicroSDReader.h"

class LoggerService {
public:
  bool begin();
  bool enqueueLogMessage(const char* data, const char* filePath);
  void synchroniseClock();

private:
  struct LogMessage {
    char data[60];
    char filePath[40];
  };

  static void taskEntry(void* parameter);
  void taskLoop();
  void logEvent(const LogMessage& message);

  MicroSDReader reader;
  QueueHandle_t queue = nullptr;
  TaskHandle_t taskHandle = nullptr;
};

#include <Arduino.h>
#include "MicroSDReader.h"

MicroSDReader sdReader;
const char* testFilePath = "/sd_test.txt";

void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("Starting microSD read/write test");

  if (!sdReader.initialise()) {
    Serial.println("MicroSD or DS3231 initialization failed");
    return;
  }

  if (!sdReader.createFile(testFilePath)) {
    Serial.println("Failed to create microSD test file");
    return;
  }

  if (!sdReader.writeToFile("MicroSD write test", testFilePath)) {
    Serial.println("Failed to write microSD test file");
    return;
  }

  Serial.println("Reading microSD test file:");
  sdReader.readFromFile(testFilePath);
  Serial.println("\nMicroSD test complete");
}

void loop() {
  delay(1000);
}

#include <Arduino.h>
#include <cstdio>

#include "MicroSDReader.h"
#include "SamM10QArduino.h"
#include "SbusInput.h"
#include "SharedI2C.h"
#include "Telemetry.h"
#include "UserInterface.h"

#include "DriveSetup.hpp"

#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WiFiType.h>

UserInterface ui;
MicroSDReader sdReader;
brain::devices::SamM10QArduino gps;
SbusInput sbusInput;
Telemetry telemetry;
bool uiReady = false;
bool sdReady = false;
bool gpsReady = false;
bool gpsLogReady = false;
bool sbusReady = false;
bool sbusLogReady = false;
bool otaReady = false;

constexpr int SBUS_RX_GPIO = 4; // Connect the receiver's SBUS output to GPIO4.
constexpr bool GPS_ENABLED = false; // Disable GPS while testing the receiver.
constexpr char TEST_FILE_PATH[] = "/sd_test.txt";
constexpr char GPS_FILE_PATH[] = "/gps.txt";
constexpr char SBUS_FILE_PATH[] = "/sbus.txt";
constexpr uint32_t SBUS_LOG_INTERVAL_MS = 100;
constexpr uint32_t TELEMETRY_INTERVAL_MS = 50;
constexpr uint32_t GPS_MAX_AGE_MS = 3000; // the GPS reports once a second


void driveTask(void* parameter) {
    drive::driveSetup();

    vTaskDelete(nullptr);
}


// Called from loop() once WiFi is up, so a missing network never blocks the rest.
void startOta() {
  ArduinoOTA.setHostname("esp32s3-dev");
  ArduinoOTA.setPassword("clanker");   // recommended
  ArduinoOTA.onStart([]() {
    drive::cutMotor(); // loop() is blocked during the whole upload
    Serial.println("OTA update started, motor cut");
  });
  ArduinoOTA.begin();
  otaReady = true;
  Serial.printf("OTA ready at %s\n", WiFi.localIP().toString().c_str());
}


void setup() {
  Serial.begin(115200);
  Serial.println("Starting main MCU modules");

  WiFi.mode(WIFI_STA);
  WiFi.begin("SSID", "PASSWORD"); // connects in the background

  const bool busAReady = SharedI2C::beginA();
  if (!busAReady) {
    Serial.println("I2C bus A failed to start (SDA 8, SCL 9)");
  }
  if (GPS_ENABLED && !SharedI2C::beginB()) {
    Serial.println("I2C bus B failed to start (SDA 15, SCL 16)");
  }

  uiReady = ui.begin();
  if (!uiReady) {
    Serial.println("UI controls unavailable; check PCF8574 and I2C wiring");
  } else {
    Serial.println("UI ready; select the DIP settings and press the button to confirm");
  }

  sdReady = sdReader.initialise();
  if (!sdReady) {
    Serial.println("MicroSD or DS3231 initialization failed");
  }

  if (sdReady) {
    if (!sdReader.createFile(TEST_FILE_PATH)) {
      Serial.println("Failed to create microSD test file");
    } else if (!sdReader.writeToFile("MicroSD write test", TEST_FILE_PATH)) {
      Serial.println("Failed to write microSD test file");
    } else {
      Serial.println("Reading microSD test file:");
      sdReader.readFromFile(TEST_FILE_PATH);
      Serial.println("\nMicroSD test complete");
    }

    if (GPS_ENABLED) {
      gpsLogReady = sdReader.createFile(GPS_FILE_PATH);
      if (!gpsLogReady) {
        Serial.println("Failed to create GPS log file");
      }
    }

    sbusLogReady = sdReader.createFile(SBUS_FILE_PATH);
    if (!sbusLogReady) {
      Serial.println("Failed to create SBUS log file");
    }
  }

  if (GPS_ENABLED) {
    gpsReady = gps.begin();
    if (!gpsReady) {
      Serial.println("SAM-M10Q not detected on I2C bus B (SDA 15, SCL 16)");
    } else {
      Serial.println("SAM-M10Q ready");
    }
  } else {
    Serial.println("GPS disabled for this test session");
  }

  if (SBUS_RX_GPIO < 0) {
    Serial.println("SBUS disabled: set SBUS_RX_GPIO when the receiver is wired");
  } else {
    sbusReady = sbusInput.begin(SBUS_RX_GPIO);
    if (!sbusReady) {
      Serial.println("SBUS UART initialization failed");
    } else {
      Serial.println("SBUS receiver ready");
    }
  }

  if (tempConfig::SPORT_GPIO < 0) {
    Serial.println("Telemetry off: set SPORT_GPIO in tempConfig.hpp when the Smart Port is wired");
  } else if (telemetry.begin(tempConfig::SPORT_GPIO, GPS_ENABLED)) {
    Serial.println("Telemetry ready");
  }

  if (GPS_ENABLED && gpsLogReady) {
    Serial.println("GPS fixes will be timestamped in /gps.txt");
  }
  if (sbusLogReady) {
    Serial.println("SBUS channel data will be timestamped in /sbus.txt");
  }
  BaseType_t result = xTaskCreate(
          driveTask,           // Task function
          "DriveSetup",        // Task name
          64 * 1024,            // Stack size: 64 KB (bytes in ESP-IDF)
          nullptr,              // Parameters
          5,                    // Priority
          nullptr                  // Task handle, not needed
      );
  if (result != pdPASS) {
    Serial.println("Failed to create drive setup task; motor unavailable");
  }
}

void loop() {
  if (!otaReady && WiFi.status() == WL_CONNECTED) {
    startOta();
  }
  if (otaReady) {
    ArduinoOTA.handle();
  }
  static uint32_t lastGpsPollMs = 0;
  static uint32_t lastGpsLogMs = 0;
  static uint32_t lastGpsErrorMs = 0;
  static uint32_t lastSbusLogMs = 0;
  static uint32_t lastSbusLogErrorMs = 0;
  static uint32_t lastStatusMs = 0;
  static uint32_t lastTelemetryMs = 0;
  static uint32_t lastGpsUpdateMs = 0;
  const uint32_t now = millis();

  if (uiReady) {
    ui.update();
  }

  const bool sbusFrameUpdated = sbusReady && sbusInput.update();
  if (drive::driveReady()) {
    if (sbusReady && sbusInput.connected()) {
      drive::driveFromStick(sbusInput.axis(tempConfig::MOTOR_THROTTLE_CHANNEL));
    } else {
      drive::disarm();
    }
  }

  if (sbusFrameUpdated && sbusLogReady &&
      now - lastSbusLogMs >= SBUS_LOG_INTERVAL_MS) {
    lastSbusLogMs = now;
    char entry[128];
    const int length = std::snprintf(
        entry,
        sizeof(entry),
        "SBUS,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
        static_cast<unsigned int>(sbusInput.raw(1)),
        static_cast<unsigned int>(sbusInput.raw(2)),
        static_cast<unsigned int>(sbusInput.raw(3)),
        static_cast<unsigned int>(sbusInput.raw(4)),
        static_cast<unsigned int>(sbusInput.raw(5)),
        static_cast<unsigned int>(sbusInput.raw(6)),
        static_cast<unsigned int>(sbusInput.raw(7)),
        static_cast<unsigned int>(sbusInput.raw(8)),
        static_cast<unsigned int>(sbusInput.raw(9)),
        static_cast<unsigned int>(sbusInput.raw(10)),
        static_cast<unsigned int>(sbusInput.raw(11)),
        static_cast<unsigned int>(sbusInput.raw(12)),
        static_cast<unsigned int>(sbusInput.raw(13)),
        static_cast<unsigned int>(sbusInput.raw(14)),
        static_cast<unsigned int>(sbusInput.raw(15)),
        static_cast<unsigned int>(sbusInput.raw(16)));
    if (length < 0 || static_cast<size_t>(length) >= sizeof(entry)) {
      Serial.println("Failed to format SBUS log entry");
    } else if (!sdReader.writeToFile(entry, SBUS_FILE_PATH) &&
               now - lastSbusLogErrorMs >= 5000) {
      lastSbusLogErrorMs = now;
      Serial.println("Failed to write SBUS log entry");
    }
  }

  if (gpsReady && now - lastGpsPollMs >= 200) {
    lastGpsPollMs = now;
    const brain::devices::GpsPollResult result = gps.poll();
    if (result == brain::devices::GpsPollResult::Error &&
        now - lastGpsErrorMs >= 5000) {
      lastGpsErrorMs = now;
      Serial.println("SAM-M10Q I2C read failed");
    } else if (result == brain::devices::GpsPollResult::Updated) {
      const brain::devices::GpsFix& fix = gps.fix();
      lastGpsUpdateMs = now;
      telemetry.updateGps(fix);
      if (gpsLogReady && fix.valid && now - lastGpsLogMs >= 1000) {
        char entry[128];
        const int length = std::snprintf(
            entry,
            sizeof(entry),
            "GPS,%.6f,%.6f,%.1f,%.2f,%.1f,%u,%u",
            fix.latDeg,
            fix.lonDeg,
            fix.altitudeM,
            fix.speedMps,
            fix.courseDeg,
            static_cast<unsigned int>(fix.satellites),
            static_cast<unsigned int>(fix.quality));
        if (length < 0 || static_cast<size_t>(length) >= sizeof(entry)) {
          Serial.println("Failed to format GPS log entry");
        } else if (!sdReader.writeToFile(entry, GPS_FILE_PATH)) {
          Serial.println("Failed to write GPS log entry");
        } else {
          lastGpsLogMs = now;
        }
      }
    }
  }

  if (telemetry.started() && now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    telemetry.update(drive::driveReadings());
    if (now - lastGpsUpdateMs > GPS_MAX_AGE_MS) {
      telemetry.clearGps();
    }
  }

  if (now - lastStatusMs >= 1000) {
    lastStatusMs = now;
    if (!GPS_ENABLED) {
      Serial.print("GPS disabled | ");
    } else {
      const brain::devices::GpsFix& fix = gps.fix();
      if (!gpsReady) {
        Serial.print("GPS unavailable | ");
      } else if (fix.valid) {
        Serial.printf(
            "GPS %.6f,%.6f sats %u | ",
            fix.latDeg,
            fix.lonDeg,
            static_cast<unsigned int>(fix.satellites));
      } else {
        Serial.print("GPS no fix | ");
      }
    }

    if (sbusReady && sbusInput.connected()) {
      Serial.printf(
          "SBUS x %+.2f y %+.2f button %u\n",
          sbusInput.axis(1),
          sbusInput.axis(2),
          sbusInput.on(3) ? 1U : 0U);
    } else if (sbusReady) {
      Serial.println("SBUS no signal");
    } else {
      Serial.println("SBUS not wired");
    }
    Serial.printf("DRIVE %s\n", drive::driveStatusText());
    if (telemetry.started()) {
      const sport::Stats s = telemetry.stats();
      Serial.printf("SPORT %s | polls %u answered %u undecodable %u badbits %u\n",
                    telemetry.linked() ? "linked" : "not linked",
                    static_cast<unsigned int>(s.polls),
                    static_cast<unsigned int>(s.answered),
                    static_cast<unsigned int>(s.undecodable),
                    static_cast<unsigned int>(s.badWireBits));
    }
  }

  delay(5);
}

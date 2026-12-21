#include <Arduino.h>
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <ctime>

#include "BusSweep.h"
#include "DS3231.h"
#include "Monitor.h"
#include "SamM10QArduino.h"
#include "SdLog.h"
#include "SbusInput.h"
#include "SharedI2C.h"
#include "Telemetry.h"
#include "UnitComms.h"
#include "UserInterface.h"

#include "DriveSetup.hpp"

#include <esp_log.h>
#include <esp_sntp.h>
#include <esp_system.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WiFiType.h>

UserInterface ui;
DS3231 rtc;
brain::devices::SamM10QArduino gps;
SbusInput sbusInput;
Telemetry telemetry;
bool uiReady = false;
bool rtcReady = false;
bool gpsReady = false;
bool sbusReady = false;
bool otaReady = false;

constexpr bool GPS_ENABLED = true; // Disable GPS while testing the receiver.
constexpr uint32_t LIFE_LOG_INTERVAL_MS = 30000;
constexpr uint32_t TELEMETRY_INTERVAL_MS = 50;
constexpr uint32_t SWEEP_INTERVAL_MS = 30000; // I2C sweep while running, 0 = only at boot
constexpr uint32_t DATA_INTERVAL_MS = 200; // DATA line (SD log and monitor), 0 = off
constexpr uint32_t GPS_MAX_AGE_MS = 3000; // the GPS reports once a second


// Swallows everything that is printed to it
class NoOutput : public Print {
public:
  size_t write(uint8_t) override { return 1; }
  size_t write(const uint8_t*, size_t length) override { return length; }
} noOutput;

std::atomic<bool> internetTimeArrived{false};

void driveTask(void* parameter) {
    // Keeps looking until the sensors are there, so they can be plugged in later. Only the first
    // report is kept for the monitor's startup messages, the repeats are live text.
    drive::driveSetup(Monitor);
    while (!drive::driveReady()) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        if (tempConfig::DEBUG_LOG) {
            drive::driveSetup(Monitor.live);
        } else {
            drive::driveSetup(noOutput); // still says it when the IMU or encoder starts
        }
    }
    if (tempConfig::USE_ENCODER) {
        Monitor.println("DRIVE: motor control running, with the encoder");
    } else {
        Monitor.printf("DRIVE: motor control running WITHOUT encoder, full stick = %.0f%% power\n",
                       tempConfig::STICK_MAX_POWER * 100.0f);
    }

    vTaskDelete(nullptr);
}


// Called from loop() once WiFi is up, so a missing network never blocks the rest.
void startOta() {
  ArduinoOTA.setHostname("esp32s3-dev");
  ArduinoOTA.setPassword("clanker");   // recommended
  ArduinoOTA.onStart([]() {
    drive::cutMotor(); // loop() is blocked during the whole upload
    Monitor.println("OTA update started, motor cut");
  });
  ArduinoOTA.onEnd([]() {
    Monitor.println("OTA update done, rebooting");
    Monitor.close();
    sdLog.finish();
  });
  ArduinoOTA.begin();
  otaReady = true;
  const String ip = WiFi.localIP().toString();
  Monitor.printf("OTA ready at %s, WiFi monitor at socket://%s:%u\n",
                 ip.c_str(), ip.c_str(), static_cast<unsigned int>(MonitorPort::PORT));
}


// Asks the internet for the time, now and then once an hour. The answer comes later, see updateClock().
void startInternetTime() {
  sntp_set_time_sync_notification_cb([](timeval*) { internetTimeArrived = true; });
  configTzTime(tempConfig::TIMEZONE, "pool.ntp.org", "time.google.com");
}

// Called from loop(): puts the time from the internet into the DS3231.
void updateClock() {
  if (!internetTimeArrived.exchange(false)) {
    return;
  }
  if (!rtcReady) {
    rtcReady = rtc.begin(); // maybe it was plugged in later
  }
  const time_t seconds = time(nullptr);
  tm local{};
  localtime_r(&seconds, &local);
  char text[24];
  std::strftime(text, sizeof(text), "%Y-%m-%d %H:%M:%S", &local);
  if (!rtcReady) {
    Monitor.printf("CLOCK: it is %s, but the DS3231 is not answering\n", text);
    return;
  }
  char before[24] = "unknown";
  rtc.getTimestamp(before, sizeof(before));
  rtc.set(local);
  static bool reported = false;
  if (!reported) {
    reported = true;
    Monitor.printf("CLOCK: set from the internet to %s (it said %s)\n", text, before);
  }
}


const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power on";
    case ESP_RST_SW:        return "software restart"; // also after an OTA update
    case ESP_RST_PANIC:     return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:       return "watchdog (something hung)";
    case ESP_RST_BROWNOUT:  return "brownout (supply voltage too low)";
    default:                return "reset button or other";
  }
}

// How the board itself is doing. `event` says why the line was written.
void logLife(const char* event) {
  const uint32_t seconds = millis() / 1000;
  char clock[24] = "no clock";
  if (rtcReady && !rtc.getTimestamp(clock, sizeof(clock))) {
    std::snprintf(clock, sizeof(clock), "clock not answering");
  }
  char wifi[16] = "off";
  if (tempConfig::WIFI_ENABLED && WiFi.status() == WL_CONNECTED) {
    std::snprintf(wifi, sizeof(wifi), "%d dBm", static_cast<int>(WiFi.RSSI()));
  }

  Monitor.live.printf("%s, up %02lu:%02lu:%02lu, %s, free memory %lu KB, wifi %s, drive %s\n",
                      event,
                      static_cast<unsigned long>(seconds / 3600),
                      static_cast<unsigned long>(seconds / 60 % 60),
                      static_cast<unsigned long>(seconds % 60),
                      clock,
                      static_cast<unsigned long>(ESP.getFreeHeap() / 1024),
                      wifi,
                      drive::driveStatusText());
}


void setup() {
  Monitor.begin(115200);
  Monitor.printf("BOOT (%s), built " __DATE__ " " __TIME__ "\n", resetReasonText());
  sdLog.begin();

  if (tempConfig::WIFI_ENABLED) {
    WiFi.mode(WIFI_STA);
    WiFi.begin("Marce", "Tekexpo2026"); // connects in the background
  } else {
    Monitor.println("WiFi is off (WIFI_ENABLED in tempConfig.hpp)");
  }

  if (tempConfig::DEBUG_LOG) Monitor.printf("PINS I2C A %u/%u, B %u/%u, C %u/%u (SDA/SCL) | SBUS %d, S.Port %d | motor PWM %u DIR %u | SD CS 10 DI 11 SCK 12 DO 13\n",
                 tempConfig::BUS_A_SDA_PIN, tempConfig::BUS_A_SCL_PIN,
                 tempConfig::BUS_B_SDA_PIN, tempConfig::BUS_B_SCL_PIN,
                 tempConfig::BUS_C_SDA_PIN, tempConfig::BUS_C_SCL_PIN,
                 tempConfig::SBUS_GPIO, tempConfig::SPORT_GPIO,
                 tempConfig::MOTOR_PWM_PIN, tempConfig::MOTOR_DIR_PIN);
  esp_log_level_set("i2c.master", ESP_LOG_NONE); // the sweep asks addresses where nobody is home
  BusSweep::atBoot(Monitor);

  if (SharedI2C::beginC()) {
    SharedI2C::reportC(Monitor);
  } else {
    Monitor.println("I2C bus C failed to start (SDA GPIO15, SCL GPIO16)");
  }

  uiReady = ui.begin();
  if (!uiReady) {
    Monitor.println("UI controls unavailable; check PCF8574 and I2C wiring");
  } else {
    Monitor.println("UI ready; select the DIP settings and press the button to confirm");
  }

  rtcReady = rtc.begin();
  if (!rtcReady) {
    Monitor.println("CLOCK: DS3231 not answering");
  } else if (rtc.lostPower()) {
    Monitor.println("CLOCK: the DS3231 had lost its time, check its battery. Wrong until the internet time arrives");
  }
  logLife("START");

  if (GPS_ENABLED) {
    gpsReady = gps.begin();
    if (!gpsReady) {
      Monitor.println("SAM-M10Q not detected on I2C bus C (SDA GPIO15, SCL GPIO16)");
    } else {
      Monitor.println("SAM-M10Q ready");
    }
  } else {
    Monitor.println("GPS disabled for this test session");
  }

  if (tempConfig::SBUS_GPIO < 0) {
    Monitor.println("SBUS disabled: set SBUS_GPIO when the receiver is wired");
  } else {
    sbusReady = sbusInput.begin(tempConfig::SBUS_GPIO);
    if (!sbusReady) {
      Monitor.println("SBUS UART initialization failed");
    } else {
      Monitor.println("SBUS receiver ready");
    }
  }

  if (tempConfig::SPORT_GPIO < 0) {
    Monitor.println("Telemetry off: set SPORT_GPIO in tempConfig.hpp when the Smart Port is wired");
  } else if (telemetry.begin(tempConfig::SPORT_GPIO, GPS_ENABLED)) {
    Monitor.println("Telemetry ready");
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
    Monitor.println("Failed to create drive setup task; motor unavailable");
  }
}

// One line with the live sensor values. "--" = no fresh measurement.
void printData() {
  char line[256];
  size_t used = 0;
  const auto add = [&](const char* format, auto... values) {
    const int length = std::snprintf(line + used, sizeof(line) - used, format, values...);
    if (length > 0) {
      used = std::min(used + static_cast<size_t>(length), sizeof(line) - 1);
    }
  };

  const drive::DriveReadings data = drive::driveReadings();
  add("DATA");
  if (sbusReady && sbusInput.connected()) {
    add(" | x %+.2f y %+.2f btn %u", sbusInput.axis(1), sbusInput.axis(2), sbusInput.on(3) ? 1U : 0U);
  } else {
    add(" | x -- y -- btn --");
  }
  if (data.rpm) add(" | rpm %+.1f", *data.rpm); else add(" | rpm --");
  if (data.dutyPct) add(" | power %+.0f%%", *data.dutyPct); else add(" | power --");
  if (data.tiltDeg) add(" | tilt %.1f", *data.tiltDeg); else add(" | tilt --");
  if (data.accelG) {
    add(" | acc x %+.2f y %+.2f z %+.2f", data.accelG->x, data.accelG->y, data.accelG->z);
  } else {
    add(" | acc --");
  }
  if (tempConfig::DEBUG_LOG && data.gyroDps) {
    add(" | gyro x %+.1f y %+.1f z %+.1f", data.gyroDps->x, data.gyroDps->y, data.gyroDps->z);
  }
  Monitor.live.println(line);
}

// One line per second: is everything connected
void printStatus() {
  char clock[24] = "no clock";
  if (rtcReady && !rtc.getTimestamp(clock, sizeof(clock))) {
    std::snprintf(clock, sizeof(clock), "no clock");
  }
  char position[64];
  const brain::devices::GpsFix& fix = gps.fix();
  if (!gpsReady) {
    std::snprintf(position, sizeof(position), "missing");
  } else if (!fix.valid) {
    std::snprintf(position, sizeof(position), "no fix");
  } else {
    std::snprintf(position, sizeof(position), "%.6f,%.6f sats %u", fix.latDeg, fix.lonDeg,
                  static_cast<unsigned int>(fix.satellites));
  }
  Monitor.live.printf("STATUS | %s | GPS %s | radio %s | telemetry %s | drive %s\n", clock, position,
                      sbusReady && sbusInput.connected() ? "ok" : "no signal",
                      telemetry.started() && telemetry.linked() ? "linked" : "not linked",
                      drive::driveStatusText());
}

// Several units: the master sends what the radio says, every unit (master too) drives its own
// track from that. The same safety gate as for the stick: after a lost link or at start, the
// command has to rest at zero before the motor follows again.
void driveAsUnit() {
  if (!unitcomms::started()) {
    if (uiReady && ui.setupConfirmed()) {
      static bool tried = false;
      if (!tried) { // a failed start is not repeated, reboot to try again
        tried = true;
        unitcomms::begin(ui.isMasterUnit(), ui.isLeftUnit());
      }
    }
  }

  const bool radioOk = sbusReady && sbusInput.connected() && !ui.inCalibrationMode();
  const float forward = radioOk ? sbusInput.axis(tempConfig::MOTOR_THROTTLE_CHANNEL) : 0.0f;
  const float turn = radioOk ? tempConfig::TURN_SIGN * sbusInput.axis(tempConfig::MOTOR_TURN_CHANNEL) : 0.0f;
  unitcomms::update(radioOk, forward, turn, static_cast<uint8_t>(drive::driveState()));

  float speed = 0.0f;
  const bool active = unitcomms::trackCommand(speed) && !ui.inCalibrationMode();
  if (drive::driveReady()) {
    if (active) {
      drive::driveFromStick(speed);
    } else {
      drive::disarm();
    }
  }
}

void loop() {
  if (tempConfig::WIFI_ENABLED && !otaReady && WiFi.status() == WL_CONNECTED) {
    startOta();
    startInternetTime();
  }
  updateClock();
  if (otaReady) {
    ArduinoOTA.handle();
  }
  static uint32_t lastGpsPollMs = 0;
  static uint32_t lastGpsErrorMs = 0;
  static uint32_t lastStatusMs = 0;
  static uint32_t lastLifeMs = 0;
  static uint32_t lastDataMs = 0;
  static uint32_t lastTelemetryMs = 0;
  static uint32_t lastGpsUpdateMs = 0;
  const uint32_t now = millis();

  if (uiReady) {
    ui.update();
  }

  if (sbusReady) {
    sbusInput.update();
  }
  static bool lastRadioConnected = false;
  const bool radioConnected = sbusReady && sbusInput.connected();
  if (radioConnected != lastRadioConnected) {
    lastRadioConnected = radioConnected;
    Monitor.live.println(radioConnected ? "RADIO connected, receiving commands" : "RADIO signal lost");
  }
  static bool lastRadioButton = false;
  const bool radioButton = radioConnected && sbusInput.on(3);
  if (radioButton != lastRadioButton) { // right away, so a quick press is never missed
    lastRadioButton = radioButton;
    Monitor.live.println(radioButton ? "RADIO button pressed" : "RADIO button released");
  }
  if (tempConfig::UNIT_LINK_ENABLED) {
    driveAsUnit();
  } else if (drive::driveReady()) {
    if (sbusReady && sbusInput.connected()) {
      drive::driveFromStick(sbusInput.axis(tempConfig::MOTOR_THROTTLE_CHANNEL));
    } else {
      drive::disarm();
    }
  }

  static drive::DriveState lastDriveState = drive::DriveState::NotReady;
  const drive::DriveState driveState = drive::driveState();
  if (driveState != lastDriveState) {
    lastDriveState = driveState;
    Monitor.live.printf("DRIVE now: %s\n", drive::driveStatusText());
  }

  // How often each wire from the receiver is high, to see whether anything is connected at all
  static uint32_t wireChecks = 0;
  static uint32_t sbusHigh = 0;
  static uint32_t sportHigh = 0;
  ++wireChecks;
  if (tempConfig::SBUS_GPIO >= 0) sbusHigh += gpio_get_level(static_cast<gpio_num_t>(tempConfig::SBUS_GPIO));
  if (tempConfig::SPORT_GPIO >= 0) sportHigh += gpio_get_level(static_cast<gpio_num_t>(tempConfig::SPORT_GPIO));

  // It can start up slower than the board, or be plugged in later
  static uint32_t lastGpsSearchMs = 0;
  if (GPS_ENABLED && !gpsReady && now - lastGpsSearchMs >= 5000) {
    lastGpsSearchMs = now;
    gpsReady = gps.begin();
    if (gpsReady) {
      Monitor.println("SAM-M10Q ready");
    }
  }

  if (gpsReady && now - lastGpsPollMs >= 200) {
    lastGpsPollMs = now;
    const brain::devices::GpsPollResult result = gps.poll();
    if (result == brain::devices::GpsPollResult::Error &&
        now - lastGpsErrorMs >= 5000) {
      lastGpsErrorMs = now;
      Monitor.println("SAM-M10Q I2C read failed");
    } else if (result == brain::devices::GpsPollResult::Updated) {
      const brain::devices::GpsFix& fix = gps.fix();
      lastGpsUpdateMs = now;
      telemetry.updateGps(fix);
    }
  }

  if (telemetry.started() && now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    telemetry.update(drive::driveReadings());
    if (now - lastGpsUpdateMs > GPS_MAX_AGE_MS) {
      telemetry.clearGps();
    }
  }

  if (now - lastLifeMs >= LIFE_LOG_INTERVAL_MS) {
    lastLifeMs = now;
    logLife("ALIVE");
  }

  static uint32_t lastSweepMs = 0;
  if (tempConfig::DEBUG_LOG && SWEEP_INTERVAL_MS > 0 && now - lastSweepMs >= SWEEP_INTERVAL_MS) {
    lastSweepMs = now;
    BusSweep::repeat(Monitor.live);
  }

  if (DATA_INTERVAL_MS > 0 && now - lastDataMs >= DATA_INTERVAL_MS) {
    lastDataMs = now;
    printData();
  }

  if (!tempConfig::DEBUG_LOG && now - lastStatusMs >= 1000) {
    lastStatusMs = now;
    printStatus();
    if (telemetry.started()) {
      telemetry.report(noOutput, 0); // also tries other reply timings while the receiver ignores us
    }
  }

  if (tempConfig::DEBUG_LOG && now - lastStatusMs >= 1000) {
    lastStatusMs = now;
    if (!GPS_ENABLED) {
      Monitor.live.print("GPS disabled | ");
    } else {
      const brain::devices::GpsFix& fix = gps.fix();
      if (!gpsReady) {
        Monitor.live.print("GPS unavailable | ");
      } else if (fix.valid) {
        Monitor.live.printf(
            "GPS %.6f,%.6f alt %.1f m speed %.2f m/s course %.0f sats %u | ",
            fix.latDeg,
            fix.lonDeg,
            fix.altitudeM,
            fix.speedMps,
            fix.courseDeg,
            static_cast<unsigned int>(fix.satellites));
      } else {
        Monitor.live.print("GPS no fix | ");
      }
    }

    static uint32_t lastReceived = 0;
    static uint32_t lastAccepted = 0;
    static uint32_t lastBytes = 0;
    const uint32_t bytes = sbusInput.bytesReceived();
    const uint32_t received = sbusInput.framesReceived();
    const uint32_t accepted = sbusInput.framesAccepted();
    if (sbusReady && sbusInput.connected()) {
      Monitor.live.printf(
          "SBUS ok, %u of %u frames good, raw CH1 %u CH2 %u CH3 %u\n",
          static_cast<unsigned int>(accepted - lastAccepted),
          static_cast<unsigned int>(received - lastReceived),
          static_cast<unsigned int>(sbusInput.raw(1)),
          static_cast<unsigned int>(sbusInput.raw(2)),
          static_cast<unsigned int>(sbusInput.raw(3)));
    } else if (sbusReady) {
      if (received != lastReceived) {
        Monitor.live.println("SBUS no signal: receiver is wired, but the radio is off or not bound");
      } else if (bytes != lastBytes) {
        Monitor.live.println("SBUS no signal: something arrives, but it is not SBUS (wrong wire, or noise)");
      } else {
        Monitor.live.println("SBUS no signal: the wire is silent. Radio off, or check power, GND and wire");
      }
    } else {
      Monitor.live.println("SBUS not wired");
    }
    lastReceived = received;
    lastAccepted = accepted;
    const uint32_t sportHighPercent = sportHigh * 100 / wireChecks;
    Monitor.live.printf("WIRES SBUS GPIO%d: %lu bytes, high %lu%% | S.Port GPIO%d: high %lu%%\n",
                        tempConfig::SBUS_GPIO,
                        static_cast<unsigned long>(bytes - lastBytes),
                        static_cast<unsigned long>(sbusHigh * 100 / wireChecks),
                        tempConfig::SPORT_GPIO,
                        static_cast<unsigned long>(sportHighPercent));
    lastBytes = bytes;
    wireChecks = sbusHigh = sportHigh = 0;
    Monitor.live.printf("DRIVE %s\n", drive::driveStatusText());
    if (telemetry.started()) {
      telemetry.report(Monitor.live, sportHighPercent);
    }
    ui.report(Monitor.live);
    unitcomms::report(Monitor.live);
    Monitor.live.printf("ANALOG ISense %lu mV, VSense %lu mV, NTC %lu mV (at the pin, not scaled)\n",
                        static_cast<unsigned long>(analogReadMilliVolts(tempConfig::ISENSE_PIN)),
                        static_cast<unsigned long>(analogReadMilliVolts(tempConfig::VSENSE_PIN)),
                        static_cast<unsigned long>(analogReadMilliVolts(tempConfig::NTC_PIN)));
    sdLog.report(Monitor.live);
  }

  delay(5);
}

#include "UserInterface.h"
#include "SharedI2C.h"
#include "Monitor.h"
#include "SdLog.h"
#include "tempConfig.hpp"

#include <esp_now.h>
#include <WiFi.h>

namespace {
constexpr uint8_t BUTTON_MASK = 0x08;     // P3
constexpr bool BUTTON_ACTIVE_LOW = false;
constexpr uint8_t MASTER_SLAVE_MASK = 0x10; // P4 DIP switch
constexpr uint8_t LEFT_RIGHT_MASK = 0x20;   // P5 DIP switch
constexpr uint8_t CALIBRATION_MASK = 0x40;  // P6 DIP switch
constexpr uint8_t LED_RED_MASK = 0x01;      // P0
constexpr uint8_t LED_GREEN_MASK = 0x02;    // P1
constexpr uint8_t LED_BLUE_MASK = 0x04;     // P2

uint32_t pressedTimes = 0;
bool isMaster = true;
bool isLeft = true;
bool calibrationMode = false;
constexpr uint32_t HOLD_TIME_MS = 1000;
constexpr uint32_t OLED_REFRESH_MS = 10000;  // repeat the same picture
constexpr uint32_t DIP_STABLE_MS = 100;      // shorter changes are ignored
constexpr uint32_t BUTTON_STABLE_MS = 30;    // debounce: shorter changes are ignored
bool lastPressed = false;
bool rebootStarted = false;
bool ignoreUntilReleased = false; // the current press has already done its job
bool abortedReboot = false;
bool setupActive = true;
bool setupLastPressed = false;
uint32_t pressStartedAt = 0;
uint8_t lastDipSwitches = 0;
bool dipSwitchesInitialized = false;
uint8_t portValue = 0;
bool portValueValid = false;
uint8_t lastSetupSwitches = 0;
uint32_t setupSwitchesSinceMs = 0;
uint32_t espNowStartedMs = 0;
bool espNowConnecting = false;

constexpr uint32_t SETUP_BLINK_MS = 500;
constexpr uint32_t ESP_NOW_BLINK_MS = 250;
// There is no real second module yet, so the connection is simulated: it takes this long
constexpr uint32_t ESP_NOW_MOCK_CONNECT_MS = 3000;
constexpr uint32_t LED_REPEAT_MS = 1000; // send the same colour again, in case a message got lost


const uint8_t MOCK_PEER_MAC[] = {
    0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF
};

void onEspNowReceive(const esp_now_recv_info_t* info,
                     const uint8_t* data,
                     int dataLength) {
  const uint8_t* macAddress = info->src_addr;

  Monitor.printf(
      "ESP-NOW received %d bytes from %02X:%02X:%02X:%02X:%02X:%02X\n",
      dataLength,
      macAddress[0], macAddress[1], macAddress[2],
      macAddress[3], macAddress[4], macAddress[5]);

  if (dataLength > 0) {
    Monitor.write(data, dataLength);
    Monitor.println();
  }
}
}

bool UserInterface::begin() {
  if (!SharedI2C::beginC()) {
    Monitor.println("I2C bus C initialization failed; UI unavailable");
    return false;
  }

  const bool expanderReady = expander_.begin();
  if (!expanderReady) {
    Monitor.println("PCF8574 not found; using configured address");
  }

  oledDisplay_.begin();

  setupActive = true;
  setupLastPressed = false;
  if (expanderReady) {
    setRgbLed(true, false, false);
  }

  oledDisplay_.drawSetupTitle();

  if (expanderReady) {
    ModuleSetup();
  }

  if (setupActive) {
    oledDisplay_.drawSetupStatus(isMaster, isLeft, calibrationMode);
  }

  pressedTimes = 0;
  lastPressed = false;
  rebootStarted = false;
  abortedReboot = false;

  return expanderReady;
}

void UserInterface::setRgbLed(bool red, bool green, bool blue) {
  uint8_t output = 0xF8;

  if (red) {
    output |= LED_RED_MASK;
  }
  if (green) {
    output |= LED_GREEN_MASK;
  }
  if (blue) {
    output |= LED_BLUE_MASK;
  }

  expander_.writePort(output);
}

// Setup: blinks red. ESP-NOW connecting: blinks blue. Connected: blue.
void UserInterface::updateLed() {
  static bool lastRed = false;
  static bool lastBlue = false;
  static uint32_t lastSentMs = 0;

  const uint32_t now = millis();
  const bool red = setupActive && now / SETUP_BLINK_MS % 2 == 0;
  const bool blue = !setupActive &&
      (!espNowConnecting || (now - espNowStartedMs) / ESP_NOW_BLINK_MS % 2 == 0);

  if (red != lastRed || blue != lastBlue || now - lastSentMs >= LED_REPEAT_MS) {
    lastRed = red;
    lastBlue = blue;
    lastSentMs = now;
    setRgbLed(red, false, blue);
  }
}

void UserInterface::ModuleSetup() {
  portValueValid = expander_.readPort(portValue);
  if (!portValueValid) {
    return;
  }

  const uint8_t setupSwitches =
      portValue &
      (MASTER_SLAVE_MASK | LEFT_RIGHT_MASK | CALIBRATION_MASK);

  if (setupSwitches != lastSetupSwitches || setupSwitchesSinceMs == 0) {
    lastSetupSwitches = setupSwitches;
    setupSwitchesSinceMs = millis();
  }
  if (millis() - setupSwitchesSinceMs < DIP_STABLE_MS) {
    return;
  }

  // Active-low DIP switches: low means the switch is ON/closed to GND.
  const bool newIsMaster =
      (setupSwitches & MASTER_SLAVE_MASK) == 0;
  const bool newIsLeft =
      (setupSwitches & LEFT_RIGHT_MASK) == 0;
  const bool newCalibrationMode =
      (setupSwitches & CALIBRATION_MASK) == 0;
  const bool configurationChanged =
      !dipSwitchesInitialized ||
      newIsMaster != isMaster ||
      newIsLeft != isLeft ||
      newCalibrationMode != calibrationMode;

  isMaster = newIsMaster;
  isLeft = newIsLeft;
  calibrationMode = newCalibrationMode;
  dipSwitchesInitialized = true;

  if (configurationChanged) {
    Monitor.printf(
        "Module configuration: %s %s %s\n",
        isMaster ? "Master" : "Slave",
        isLeft ? "Left" : "Right",
        calibrationMode ? "Calibration" : "Normal");

    if (setupActive) {
      oledDisplay_.drawSetupStatus(isMaster, isLeft, calibrationMode);
    }
  }
}

void UserInterface::update() {
  ModuleSetup();

  // Not while the bus has problems: every failed transfer holds up loop()
  static uint32_t lastRefreshMs = 0;
  if (portValueValid && millis() - lastRefreshMs >= OLED_REFRESH_MS) {
    lastRefreshMs = millis();
    oledDisplay_.refresh();
  }

  if (espNowConnecting && millis() - espNowStartedMs >= ESP_NOW_MOCK_CONNECT_MS) {
    espNowConnecting = false;
    Monitor.println("ESP-NOW connected (simulated)");
  }
  updateLed();

  if (!portValueValid) {
    return; // a failed read says nothing about the button, keep what we knew
  }

  const bool buttonLevelHigh = (portValue & BUTTON_MASK) != 0;
  const bool pressedNow = BUTTON_ACTIVE_LOW ? !buttonLevelHigh : buttonLevelHigh;
  static bool pressed = false;
  static bool lastPressedNow = false;
  static uint32_t pressedNowSinceMs = 0;
  if (pressedNow != lastPressedNow) {
    lastPressedNow = pressedNow;
    pressedNowSinceMs = millis();
  }
  if (millis() - pressedNowSinceMs >= BUTTON_STABLE_MS) {
    pressed = pressedNow;
  }

  if (setupActive) {
    if (pressed && !setupLastPressed) {
      setupActive = false;
      ignoreUntilReleased = true;
      pressedTimes = 0;
      espNowSetup();

      Monitor.printf(
          "Setup confirmed: %s %s\n",
          isMaster ? "Master" : "Slave",
          isLeft ? "Left" : "Right");

      oledDisplay_.drawScreen1();
    }

    setupLastPressed = pressed;
    lastPressed = pressed;
    return;
  }

  // E.g. the press that confirmed the setup must not also switch the screen or start a reboot
  if (ignoreUntilReleased) {
    ignoreUntilReleased = pressed;
    lastPressed = pressed;
    return;
  }

  const uint32_t now = millis();

  if (pressed && !lastPressed) {
    pressStartedAt = now;
    rebootStarted = false;
  }

  if (pressed &&
      !rebootStarted &&
      now - pressStartedAt >= HOLD_TIME_MS) {
    rebootStarted = true;
    moduleReboot();
    restorePreviousScreen();
    ignoreUntilReleased = true;
    rebootStarted = false;
    lastPressed = pressed;
    return;
  }

  if (!pressed && lastPressed) {
    if (!abortedReboot) {
      ++pressedTimes;

      if (pressedTimes % 3 == 0) {
        oledDisplay_.drawScreen1();
      } else if (pressedTimes % 3 == 1) {
        oledDisplay_.drawScreen2(isMaster, isLeft, calibrationMode);
      } else {
        oledDisplay_.drawScreen3();
      }
    }

    abortedReboot = false;
  }

  lastPressed = pressed;
}

void UserInterface::report(Print& out) {
  if (!portValueValid) {
    out.println("UI expander not answering");
    return;
  }
  out.printf("UI port 0x%02X | button %u | DIP: %s %s %s | %s\n",
             static_cast<unsigned int>(portValue),
             (portValue & BUTTON_MASK) != 0 ? 1U : 0U,
             isMaster ? "master" : "slave", isLeft ? "left" : "right",
             calibrationMode ? "calibration" : "normal",
             setupActive ? "waiting for the button" : "setup confirmed");
}

bool UserInterface::buttonPressed() {
  uint8_t portValue = 0;
  if (!expander_.readPort(portValue)) {
    return false;
  }

  const bool buttonLevelHigh = (portValue & BUTTON_MASK) != 0;
  return BUTTON_ACTIVE_LOW ? !buttonLevelHigh : buttonLevelHigh;
}



// Waits, but stops when the button is released. Debounced too: one odd reading does not count.
bool UserInterface::heldFor(uint32_t ms) {
  const uint32_t start = millis();
  uint32_t lastPressedMs = start;
  while (millis() - start < ms) {
    if (buttonPressed()) {
      lastPressedMs = millis();
    } else if (millis() - lastPressedMs >= BUTTON_STABLE_MS) {
      return false;
    }
    delay(10);
  }
  return true;
}

void UserInterface::moduleReboot() {
  oledDisplay_.drawRebooting();
  if (!heldFor(1000)) {
    Monitor.println("Button released, aborting reboot.");
    return;
  }

  for (uint8_t i = 5; i > 0; i--) {
    Monitor.printf("Button pressed, rebooting in %d seconds...\n", i);
    oledDisplay_.drawRebootCountdown(i);
    if (!heldFor(1000)) {
      Monitor.println("Button released, aborting reboot.");
      return;
    }
  }
  oledDisplay_.drawRebooting();
  delay(2000);
  Monitor.println("Rebooting (button held)");
  Monitor.close();
  sdLog.finish();
  ESP.restart();
}

void UserInterface::restorePreviousScreen() {
  if (pressedTimes % 3 == 0) {
    oledDisplay_.drawScreen1();
  } else if (pressedTimes % 3 == 1) {
    oledDisplay_.drawScreen2(isMaster, isLeft, calibrationMode);
  } else {
    oledDisplay_.drawScreen3();
  }
}
bool UserInterface::setupConfirmed() const { return !setupActive; }
bool UserInterface::isMasterUnit() const { return isMaster; }
bool UserInterface::isLeftUnit() const { return isLeft; }
bool UserInterface::inCalibrationMode() const { return calibrationMode; }

void UserInterface::espNowSetup() {
  if (tempConfig::UNIT_LINK_ENABLED) {
    return; // UnitComms starts ESP-NOW, the mock below is not needed
  }
  espNowConnecting = true;
  espNowStartedMs = millis();
  Monitor.println("ESP-NOW connecting (simulated)");

  if (!tempConfig::WIFI_ENABLED) {
    Monitor.println("ESP-NOW off (WIFI_ENABLED is false)");
    return;
  }

  WiFi.mode(WIFI_MODE_STA);
  if (WiFi.status() != WL_CONNECTED) {
    // Stops the search for the access point: it hops channels, which breaks ESP-NOW.
    // When already connected, stay connected: OTA needs it.
    WiFi.disconnect();
  }

  esp_err_t result = esp_now_init();
  if (result != ESP_OK) {
    Monitor.printf("ESP-NOW initialization failed: %s\n",
                  esp_err_to_name(result));
    return;
  }

  result = esp_now_register_recv_cb(onEspNowReceive);
  if (result != ESP_OK) {
    Monitor.printf("ESP-NOW receive callback failed: %s\n",
                  esp_err_to_name(result));
    return;
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, MOCK_PEER_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;

  result = esp_now_add_peer(&peer);
  if (result != ESP_OK) {
    Monitor.printf("Mock ESP-NOW peer setup failed: %s\n",
                  esp_err_to_name(result));
    return;
  }

  Monitor.println("ESP-NOW initialized");
  Monitor.println("Mock peer: AA:BB:CC:DD:EE:FF");
}

bool UserInterface::sendEspNowMessage(const uint8_t* data, size_t length) {
  if (data == nullptr || length == 0) {
    return false;
  }

  return esp_now_send(MOCK_PEER_MAC, data, length) == ESP_OK;
}


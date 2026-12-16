#include "UserInterface.h"
#include "SharedI2C.h"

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
bool lastPressed = false;
bool rebootStarted = false;
bool abortedReboot = false;
bool setupActive = true;
bool setupLastPressed = false;
uint32_t pressStartedAt = 0;
uint8_t lastDipSwitches = 0;
bool dipSwitchesInitialized = false;
uint8_t portValue = 0;
bool portValueValid = false;
uint8_t lastSetupSwitches = 0;
uint8_t setupSwitchSamples = 0;
uint32_t setupLedLastToggleMs = 0;
bool setupLedRedOn = false;
uint32_t espNowLedStartedMs = 0;
uint32_t espNowLedLastToggleMs = 0;
bool espNowLedBlueOn = false;
bool espNowSetupActive = false;


const uint8_t MOCK_PEER_MAC[] = {
    0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF
};

void onEspNowReceive(const esp_now_recv_info_t* info,
                     const uint8_t* data,
                     int dataLength) {
  const uint8_t* macAddress = info->src_addr;

  Serial.printf(
      "ESP-NOW received %d bytes from %02X:%02X:%02X:%02X:%02X:%02X\n",
      dataLength,
      macAddress[0], macAddress[1], macAddress[2],
      macAddress[3], macAddress[4], macAddress[5]);

  if (dataLength > 0) {
    Serial.write(data, dataLength);
    Serial.println();
  }
}
}

bool UserInterface::begin() {
  if (!SharedI2C::beginA()) {
    Serial.println("I2C bus A initialization failed; UI unavailable");
    return false;
  }

  const bool expanderReady = expander_.begin();
  if (!expanderReady) {
    Serial.println("PCF8574 not found; using configured address");
  }

  oledDisplay_.begin();

  setupActive = true;
  setupLastPressed = false;
  setupLedLastToggleMs = millis();
  setupLedRedOn = true;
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

void UserInterface::ModuleSetup() {
  portValueValid = expander_.readPort(portValue);
  if (!portValueValid) {
    return;
  }

  const uint8_t setupSwitches =
      portValue &
      (MASTER_SLAVE_MASK | LEFT_RIGHT_MASK | CALIBRATION_MASK);

  if (setupSwitches == lastSetupSwitches) {
    if (setupSwitchSamples < 3) { // stop at 3, otherwise it wraps around at 256
      ++setupSwitchSamples;
    }
  } else {
    lastSetupSwitches = setupSwitches;
    setupSwitchSamples = 1;
  }

  if (setupSwitchSamples < 3) {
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
    Serial.printf(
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

  if (setupActive) {
    const uint32_t now = millis();
    if (now - setupLedLastToggleMs >= 500) {
      setupLedLastToggleMs = now;
      setupLedRedOn = !setupLedRedOn;
      setRgbLed(setupLedRedOn, false, false);
    }
  } else if (espNowSetupActive) {
    const uint32_t now = millis();
    if (now - espNowLedLastToggleMs >= 250) {
      espNowLedLastToggleMs = now;
      espNowLedBlueOn = !espNowLedBlueOn;
      setRgbLed(false, false, espNowLedBlueOn);
    }

    if (now - espNowLedStartedMs >= 2000) {
      espNowSetupActive = false;
      setRgbLed(false, false, true);
    }
  }

  const bool buttonLevelHigh = (portValue & BUTTON_MASK) != 0;
  const bool pressed = portValueValid &&
      (BUTTON_ACTIVE_LOW ? !buttonLevelHigh : buttonLevelHigh);

  if (setupActive) {
    if (pressed && !setupLastPressed) {
      setupActive = false;
      pressedTimes = 0;
      espNowSetup();

      Serial.printf(
          "Setup confirmed: %s %s\n",
          isMaster ? "Master" : "Slave",
          isLeft ? "Left" : "Right");

      oledDisplay_.drawScreen1();
    }

    setupLastPressed = pressed;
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
    abortedReboot = true;
    rebootStarted = false;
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

bool UserInterface::buttonPressed() {
  uint8_t portValue = 0;
  if (!expander_.readPort(portValue)) {
    return false;
  }

  const bool buttonLevelHigh = (portValue & BUTTON_MASK) != 0;
  return BUTTON_ACTIVE_LOW ? !buttonLevelHigh : buttonLevelHigh;
}



void UserInterface::moduleReboot() {
  oledDisplay_.drawRebooting();
  delay(1000);

  for (uint8_t i = 5; i > 0; i--) {
    if (buttonPressed()) {
      Serial.printf("Button pressed, rebooting in %d seconds...\n", i);
    } else {
      Serial.println("Button released, aborting reboot.");
      return;
    }
    oledDisplay_.drawRebootCountdown(i);
    delay(1000);
  }
  oledDisplay_.drawRebooting();
  delay(2000);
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
void UserInterface::espNowSetup() {
  espNowSetupActive = true;
  espNowLedStartedMs = millis();
  espNowLedLastToggleMs = millis();
  espNowLedBlueOn = false;
  setRgbLed(false, false, true);

  WiFi.mode(WIFI_MODE_STA);
  if (WiFi.status() != WL_CONNECTED) {
    // Stops the search for the access point: it hops channels, which breaks ESP-NOW.
    // When already connected, stay connected: OTA needs it.
    WiFi.disconnect();
  }

  esp_err_t result = esp_now_init();
  if (result != ESP_OK) {
    Serial.printf("ESP-NOW initialization failed: %s\n",
                  esp_err_to_name(result));
    return;
  }

  result = esp_now_register_recv_cb(onEspNowReceive);
  if (result != ESP_OK) {
    Serial.printf("ESP-NOW receive callback failed: %s\n",
                  esp_err_to_name(result));
    return;
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, MOCK_PEER_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;

  result = esp_now_add_peer(&peer);
  if (result != ESP_OK) {
    Serial.printf("Mock ESP-NOW peer setup failed: %s\n",
                  esp_err_to_name(result));
    return;
  }

  Serial.println("ESP-NOW initialized");
  Serial.println("Mock peer: AA:BB:CC:DD:EE:FF");
}

bool UserInterface::sendEspNowMessage(const uint8_t* data, size_t length) {
  if (data == nullptr || length == 0) {
    return false;
  }

  return esp_now_send(MOCK_PEER_MAC, data, length) == ESP_OK;
}


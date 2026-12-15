#include <Arduino.h>
#include <ESP32-TWAI-CAN.hpp>

#define CAN_TX 5
#define CAN_RX 4

#ifndef CAN_SEND_HELLO
#define CAN_SEND_HELLO 1
#endif

#ifndef CAN_SELF_TEST
#define CAN_SELF_TEST 0
#endif

namespace {
constexpr uint32_t TEST_FRAME_ID = 0x123;
constexpr uint8_t TEST_CHARACTER = '?';
constexpr uint32_t SEND_INTERVAL_MS = 1000;

CanFrame rxFrame{};
bool canStarted = false;

bool sendTestCharacter() {
  CanFrame frame{};
  frame.identifier = TEST_FRAME_ID;
  frame.extd = 0;
  frame.data_length_code = 1;
  frame.data[0] = TEST_CHARACTER;
#if CAN_SELF_TEST
  frame.self = 1;
#endif
  return ESP32Can.writeFrame(frame);
}
}

void canSetup() {
#if CAN_SELF_TEST
  twai_general_config_t selfTestConfig =
      TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX,
                                  TWAI_MODE_NO_ACK);
  selfTestConfig.tx_queue_len = 1;
  selfTestConfig.rx_queue_len = 5;
  canStarted = ESP32Can.begin(
      ESP32Can.convertSpeed(500), CAN_TX, CAN_RX, 1, 5,
      nullptr, &selfTestConfig, nullptr);
#else
  canStarted = ESP32Can.begin(
      ESP32Can.convertSpeed(100), CAN_TX, CAN_RX, 1, 5);
#endif
  Serial.println(canStarted ? "CAN bus started!" : "CAN bus failed!");
#if CAN_SELF_TEST
  Serial.println("CAN mode: internal no-ACK self-test");
#else
#if CAN_SEND_HELLO
  Serial.println("CAN role: sender");
#else
  Serial.println("CAN role: receiver");
#endif
#endif
}

void canLoop() {
  if (!canStarted) {
    return;
  }

#if CAN_SELF_TEST
  static bool attempted = false;
  static bool finished = false;
  static uint32_t testStartedAt = 0;

  if (!attempted) {
    attempted = true;
    testStartedAt = millis();
    if (!sendTestCharacter()) {
      Serial.println("SELF-TEST FAIL: could not queue test frame");
      finished = true;
    }
  }

  while (ESP32Can.readFrame(rxFrame, 0)) {
    if (rxFrame.identifier == TEST_FRAME_ID &&
        rxFrame.data_length_code == 1 &&
        rxFrame.data[0] == TEST_CHARACTER) {
      Serial.println("SELF-TEST PASS: received own frame");
      finished = true;
    }
  }

  if (!finished && millis() - testStartedAt >= 2000) {
    Serial.println("SELF-TEST FAIL: no looped-back frame");
    finished = true;
  }
#elif CAN_SEND_HELLO
  static uint32_t lastSent = 0;
  const uint32_t now = millis();
  if (now - lastSent >= SEND_INTERVAL_MS) {
    lastSent = now;
    Serial.println(sendTestCharacter()
                       ? "Queued character A (delivery not confirmed)"
                       : "Failed to queue character A");
  }
#else
  while (ESP32Can.readFrame(rxFrame, 0)) {
    if (rxFrame.identifier == TEST_FRAME_ID &&
        rxFrame.data_length_code == 1 &&
        rxFrame.data[0] == TEST_CHARACTER) {
      Serial.println("Received character A");
    }
  }
#endif
}

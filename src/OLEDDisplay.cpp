#include "OLEDDisplay.h"

#include <cstdio>

OLEDDisplay::OLEDDisplay(std::uint8_t address)
    : address_(address),
      display_(U8G2_R0, U8X8_PIN_NONE) {}

void OLEDDisplay::begin() {
  display_.setI2CAddress(static_cast<std::uint8_t>(address_ << 1));
  display_.begin();
}

void OLEDDisplay::drawSetupTitle() {
  display_.clearBuffer();
  display_.setFont(u8g2_font_t0_16_tf);
  display_.drawUTF8(2, 14, "Board Setup");
  display_.sendBuffer();
}

void OLEDDisplay::drawSetupStatus(bool isMaster,
                                  bool isLeft,
                                  bool calibrationMode) {
  display_.clearBuffer();
  display_.setFont(u8g2_font_t0_16_tf);
  display_.drawUTF8(2, 14, "Board Setup");
  display_.setFont(u8g2_font_6x10_tr);
  display_.drawStr(2, 23, isMaster ? "Master" : "Slave");
  display_.drawStr(70, 23, isLeft ? "Left" : "Right");
  display_.drawStr(2, 31, calibrationMode ? "Calibration" : "Normal");
  display_.sendBuffer();
}

void OLEDDisplay::drawScreen1() {
  display_.clearBuffer();
  display_.setFont(u8g2_font_t0_16_tf); // _tf has the degree sign, _tr doesn't
  display_.drawUTF8(2, 14, "Main: 30°C");
  display_.drawUTF8(2, 30, "Drive: 34°C");
  display_.sendBuffer();
}

void OLEDDisplay::drawScreen2(bool isMaster,
                              bool isLeft,
                              bool calibrationMode) {
  display_.clearBuffer();
  display_.setFont(u8g2_font_6x10_tr);
  display_.drawStr(2, 10, isMaster ? "Role: Master" : "Role: Slave");
  display_.drawStr(2, 21, isLeft ? "Side: Left" : "Side: Right");
  display_.drawStr(2, 31,
                   calibrationMode ? "Mode: Calibration" : "Mode: Regular");
  display_.sendBuffer();
}

void OLEDDisplay::drawScreen3() {
  display_.clearBuffer();
  display_.setFont(u8g2_font_t0_16_tf);
  display_.drawStr(2, 14, "SoC: 100%");
  display_.drawUTF8(2, 30, "Battery: 28°C");
  display_.sendBuffer();
}

void OLEDDisplay::drawRebooting() {
  display_.clearBuffer();
  display_.setFont(u8g2_font_t0_16_tr);
  display_.drawStr(17, 20, "Rebooting...");
  display_.sendBuffer();
}

void OLEDDisplay::drawRebootCountdown(std::uint8_t secondsRemaining) {
  char countdown[4];
  std::snprintf(countdown, sizeof(countdown), "%u",
                static_cast<unsigned int>(secondsRemaining));

  display_.clearBuffer();
  display_.setFont(u8g2_font_t0_16_tr);
  display_.drawStr(17, 20, countdown);
  display_.sendBuffer();
}

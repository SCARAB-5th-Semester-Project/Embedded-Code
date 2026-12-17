#include "OLEDDisplay.h"

#include <Wire.h>

#include <cstdio>

namespace {

// The library raises the speed of the whole bus and leaves it there. The other chips on it stay at
// their own speed: this puts it back.
class RestoreBusSpeed {
public:
  ~RestoreBusSpeed() { Wire.setClock(speed_); }

private:
  std::uint32_t speed_ = Wire.getClock();
};

} // namespace

OLEDDisplay::OLEDDisplay(std::uint8_t address)
    : address_(address),
      display_(U8G2_R0, U8X8_PIN_NONE) {}

void OLEDDisplay::begin() {
  display_.setI2CAddress(static_cast<std::uint8_t>(address_ << 1));
  const RestoreBusSpeed restore;
  display_.setBusClock(100000); // same as the rest of bus C. A picture takes about 55 ms
  display_.begin();
  configure();
}

void OLEDDisplay::configure() {
  display_.sendF("ca", 0xA8, tempConfig::OLED_128X64 ? 0x3F : 0x1F); // number of rows - 1
  display_.sendF("ca", 0xD3, 0x00); // no vertical shift
  display_.sendF("c", 0x40);        // start at row 0
  display_.sendF("ca", 0x20, 0x02); // page mode: the library positions every strip with page commands
  display_.sendF("c", 0xA1);        // left to right
  display_.sendF("c", 0xC8);        // top to bottom
  display_.sendF("ca", 0xDA, tempConfig::OLED_128X64 ? 0x12 : 0x02); // how the rows are wired to the chip
  display_.sendF("ca", 0x8D, 0x14); // the display's own voltage supply on
  display_.sendF("c", 0xA4);        // show the memory
  display_.sendF("c", 0xA6);        // not inverted
  display_.sendF("c", 0xAF);        // on
}

void OLEDDisplay::send() {
  const RestoreBusSpeed restore;
  display_.sendBuffer();
}

void OLEDDisplay::refresh() {
  const RestoreBusSpeed restore;
  configure();
  send();
}

void OLEDDisplay::centred(int baseline, const char* text) {
  display_.drawUTF8((display_.getDisplayWidth() - display_.getUTF8Width(text)) / 2, baseline, text);
}

void OLEDDisplay::row(int baseline, const char* label, const char* value) {
  constexpr int MARGIN = 2;
  display_.drawUTF8(MARGIN, baseline, label);
  display_.drawUTF8(display_.getDisplayWidth() - MARGIN - display_.getUTF8Width(value), baseline, value);
}

void OLEDDisplay::drawSetupTitle() {
  display_.clearBuffer();
  display_.setFont(u8g2_font_7x13B_tf);
  centred(20, "Board Setup");
  send();
}

void OLEDDisplay::drawSetupStatus(bool isMaster,
                                  bool isLeft,
                                  bool calibrationMode) {
  display_.clearBuffer();
  display_.setFont(u8g2_font_6x10_tf);
  centred(8, "Board Setup");
  display_.drawHLine(0, 10, display_.getDisplayWidth());
  row(20, isMaster ? "Master" : "Slave", isLeft ? "Left" : "Right");
  row(30, "Mode", calibrationMode ? "Calibration" : "Normal");
  send();
}

void OLEDDisplay::drawScreen1() {
  display_.clearBuffer();
  display_.setFont(u8g2_font_7x13_tf);
  row(12, "Main", "30°C");
  row(28, "Drive", "34°C");
  send();
}

void OLEDDisplay::drawScreen2(bool isMaster,
                              bool isLeft,
                              bool calibrationMode) {
  display_.clearBuffer();
  display_.setFont(u8g2_font_6x10_tf);
  row(8, "Role", isMaster ? "Master" : "Slave");
  row(19, "Side", isLeft ? "Left" : "Right");
  row(30, "Mode", calibrationMode ? "Calibration" : "Normal");
  send();
}

void OLEDDisplay::drawScreen3() {
  display_.clearBuffer();
  display_.setFont(u8g2_font_7x13_tf);
  row(12, "Charge", "100%");
  row(28, "Battery", "28°C");
  send();
}

void OLEDDisplay::drawRebooting() {
  display_.clearBuffer();
  display_.setFont(u8g2_font_7x13B_tf);
  centred(20, "Rebooting...");
  send();
}

void OLEDDisplay::drawRebootCountdown(std::uint8_t secondsRemaining) {
  char countdown[20];
  std::snprintf(countdown, sizeof(countdown), "Reboot in %u",
                static_cast<unsigned int>(secondsRemaining));

  display_.clearBuffer();
  display_.setFont(u8g2_font_7x13B_tf);
  centred(20, countdown);
  send();
}

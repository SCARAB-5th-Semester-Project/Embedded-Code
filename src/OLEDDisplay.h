#pragma once

#include <cstdint>
#include <type_traits>
#include <U8g2lib.h>

#include "tempConfig.hpp"

class OLEDDisplay {
public:
    static constexpr std::uint8_t DEFAULT_I2C_ADDRESS = 0x3C;

    explicit OLEDDisplay(
        std::uint8_t address = DEFAULT_I2C_ADDRESS);

    void begin();
    // Sends the current screen again (about 15 ms), so errors on the wire don't stay visible
    void refresh();
    void drawSetupTitle();
    void drawSetupStatus(bool isMaster, bool isLeft, bool calibrationMode);
    void drawScreen1();
    void drawScreen2(bool isMaster, bool isLeft, bool calibrationMode);
    void drawScreen3();
    void drawRebooting();
    void drawRebootCountdown(std::uint8_t secondsRemaining);

private:
    void send();      // shows what was drawn
    void configure(); // the panel settings, safe to repeat while it shows something
    void centred(int baseline, const char* text);
    void row(int baseline, const char* label, const char* value); // label left, value right

    std::uint8_t address_;
    std::conditional_t<tempConfig::OLED_128X64,
                       U8G2_SSD1306_128X64_NONAME_F_HW_I2C,
                       U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C> display_;
};
#pragma once

#include <cstdint>
#include <U8g2lib.h>

class OLEDDisplay {
public:
    static constexpr std::uint8_t DEFAULT_I2C_ADDRESS = 0x3C;

    explicit OLEDDisplay(
        std::uint8_t address = DEFAULT_I2C_ADDRESS);

    void begin();
    void drawSetupTitle();
    void drawSetupStatus(bool isMaster, bool isLeft, bool calibrationMode);
    void drawScreen1();
    void drawScreen2(bool isMaster, bool isLeft, bool calibrationMode);
    void drawScreen3();
    void drawRebooting();
    void drawRebootCountdown(std::uint8_t secondsRemaining);

private:
    std::uint8_t address_;
    U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C display_;
};
#pragma once

// Every pin, port and I2C address of the Brain (Main MCU) board, in one place.
// Sources: Main MCU pin table, the hand-drawn block schematic, the I2C bus table (Nov 2026).
//
// GPIO_NUM_NC means "not decided yet". Brain::begin() skips any part whose pins are still NC
// (and says so in the log), so the rest of the board keeps working while the pinout is unfinished.
// When electrical fixes a pin, change it HERE and nowhere else.

#include <cstdint>

#include <driver/gpio.h>
#include <driver/i2c_types.h>
#include <driver/uart.h>

namespace brain::pins {

// ---- Fixed by the ESP32-S3 module (known) ----
constexpr gpio_num_t ConsoleTx  = GPIO_NUM_43;  // UART0 -> MCP2221A USB-UART (logs, flashing)
constexpr gpio_num_t ConsoleRx  = GPIO_NUM_44;
constexpr gpio_num_t JtagMtck   = GPIO_NUM_39;  // JTAG header, GPIO39..42
constexpr gpio_num_t JtagMtdo   = GPIO_NUM_40;
constexpr gpio_num_t JtagMtdi   = GPIO_NUM_41;
constexpr gpio_num_t JtagMtms   = GPIO_NUM_42;
constexpr gpio_num_t BootButton = GPIO_NUM_0;   // strapping pin: read only, never drive it

// ---- RX8R-Pro (through the logic level shifter) ----
constexpr gpio_num_t SbusRx  = GPIO_NUM_4;  // prototype wiring, confirm for the PCB. UART RX, inverted (done in the UART)
constexpr gpio_num_t SportTx = GPIO_NUM_5;  // prototype wiring, confirm for the PCB. S.Port telemetry, single wire, inverted

// ---- CAN (TCAN3414) ----
constexpr gpio_num_t CanTx       = GPIO_NUM_NC;  // TODO pin
constexpr gpio_num_t CanRx       = GPIO_NUM_NC;  // TODO pin
constexpr gpio_num_t CanStandby  = GPIO_NUM_NC;  // TODO pin. STB has an internal pull-up = standby when high
constexpr gpio_num_t CanShutdown = GPIO_NUM_NC;  // TODO pin

// ---- microSD (SPI) ----
constexpr gpio_num_t SdSck  = GPIO_NUM_12;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t SdMosi = GPIO_NUM_11;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t SdMiso = GPIO_NUM_13;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t SdCs   = GPIO_NUM_10;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t SdCd   = GPIO_NUM_14;  // prototype wiring. Card detect, optional

// ---- I2C buses ----
// The drive board uses SDA_A 17 / SCL_A 18 and SDA_B 15 / SCL_B 16. Likely the same here: confirm.
constexpr gpio_num_t I2cASda = GPIO_NUM_17;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t I2cAScl = GPIO_NUM_18;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t I2cBSda = GPIO_NUM_15;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t I2cBScl = GPIO_NUM_16;  // prototype wiring, confirm for the PCB

// ---- SAM-M10Q GPS (data over I2C bus B) ----
constexpr gpio_num_t GpsReset     = GPIO_NUM_NC;  // TODO pin. RESET_N, active low, hold low >= 1 ms to reset
constexpr gpio_num_t GpsExtInt    = GPIO_NUM_NC;  // TODO pin. output from the ESP to the GPS
// !! TIMEPULSE is tied to SAFEBOOT_N through 1 kOhm. If this pin is pulled low at startup the GPS
// !! boots into safe mode. Keep it an input with NO pull-down, never drive it.
constexpr gpio_num_t GpsTimepulse = GPIO_NUM_NC;  // TODO pin. 1 PPS from the GPS

// ---- DS3231 RTC ----
constexpr gpio_num_t RtcIntSqw = GPIO_NUM_NC;  // TODO pin. INT/SQW, input

// ---- HC-SR04 ultrasonic x2 (5 V parts, Echo goes through the level shifter) ----
constexpr gpio_num_t UsFrontTrig = GPIO_NUM_6;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t UsFrontEcho = GPIO_NUM_7;  // prototype wiring, confirm for the PCB
constexpr gpio_num_t UsBackTrig  = GPIO_NUM_NC;  // TODO pin
constexpr gpio_num_t UsBackEcho  = GPIO_NUM_NC;  // TODO pin

constexpr bool assigned(gpio_num_t p) { return p != GPIO_NUM_NC; }

} // namespace brain::pins

namespace brain::ports {

constexpr uart_port_t    Console = UART_NUM_0;  // MCP2221A
constexpr uart_port_t    Sbus    = UART_NUM_1;
constexpr uart_port_t    Sport   = UART_NUM_2;  // S3 has 3 UARTs: all used, so the GPS is on I2C
constexpr i2c_port_num_t I2cA    = 0;
constexpr i2c_port_num_t I2cB    = 1;

} // namespace brain::ports

namespace brain::i2c {

// Bus A: compass, OLED, RTC (+ PCF8574 until told otherwise)
constexpr uint8_t Compass  = 0x30;  // PMOD CMPS2 (MMC34160PJ), fixed address
constexpr uint8_t Oled     = 0x3C;  // 0.91" SSD1306 128x32 ("maybe")
constexpr uint8_t Rtc      = 0x68;  // DS3231, fixed address
constexpr uint8_t Expander = 0x38;  // PCF8574AN (A variant: 0x38..0x3F, set by A2..A0)
constexpr bool    ExpanderOnBusA = true;  // TODO: not in the I2C table yet, confirm the bus

// Bus B: board temperature, GPS
constexpr uint8_t BoardTemp = 0x48;  // LM75 (1001 A2 A1 A0)
constexpr uint8_t Gps       = 0x42;  // SAM-M10Q, u-blox default

// Clock speeds per device (the bus runs each transfer at the device's speed)
constexpr uint32_t Fast     = 400'000;
constexpr uint32_t Standard = 100'000;  // PCF8574 is a 100 kHz part

} // namespace brain::i2c

namespace brain::expander {

// Which PCF8574 pin does what. TODO: confirm with electrical.
constexpr uint8_t DipFirstBit = 0;     // DIP 0..3 = P0..P3 (inputs)
constexpr uint8_t LedFirstBit = 4;     // LED 0..3 = P4..P7 (outputs)
constexpr uint8_t DipCount    = 4;
constexpr uint8_t LedCount    = 4;
constexpr uint8_t InputMask   = 0x0F;  // P0..P3 are inputs
constexpr bool    LedActiveLow = true; // the PCF8574 can sink current but barely source it
constexpr bool    DipOnIsLow   = true; // a closed DIP switch usually pulls the pin to GND

} // namespace brain::expander

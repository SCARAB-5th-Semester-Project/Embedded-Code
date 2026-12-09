#include "SelfTest.hpp"

#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/spi_master.h>
#include <esp_attr.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "BoardPins.hpp"
#include "DeviceInfo.hpp"
#include "Portable.hpp"

namespace brain::selftest {

namespace {

// ------------------------------------------------------------------ reporting

enum class S { Ok, Fail, Skip, Info };

int gOk = 0, gFail = 0, gSkip = 0;

void report(S s, const char* part, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
void report(S s, const char* part, const char* fmt, ...) {
    const char* tag = "[ .. ]";
    switch (s) {
        case S::Ok:   tag = "[ OK ]"; gOk++;   break;
        case S::Fail: tag = "[FAIL]"; gFail++; break;
        case S::Skip: tag = "[skip]"; gSkip++; break;
        case S::Info: break;
    }
    char detail[160];
    va_list args;
    va_start(args, fmt);
    vsnprintf(detail, sizeof detail, fmt, args);
    va_end(args);
    printf("  %s %-30s %s\n", tag, part, detail);
}

// ------------------------------------------------------------------ I2C

struct Known {
    uint8_t     addr;
    const char* name;
};

const Known kKnown[] = {
    {i2c::Compass,   "compass (MMC34160)"},
    {i2c::Rtc,       "RTC (DS3231)"},
    {i2c::Gps,       "GPS (SAM-M10Q)"},
    {i2c::BoardTemp, "board temperature (LM75)"},
    {i2c::Expander,  "I/O expander (PCF8574)"},
    {i2c::Oled,      "OLED"},
    {0x57,           "EEPROM on the DS3231 board (normal)"},
};

const char* nameOf(uint8_t addr) {
    for (const auto& k : kKnown) {
        if (k.addr == addr) return k.name;
    }
    return "unknown device";
}

// What is wired right now. Edit these lists as more parts get connected.
const uint8_t kExpectedA[] = {i2c::Compass, i2c::Rtc};
const uint8_t kExpectedB[] = {i2c::Gps};

void checkI2c(const char* bus, gpio_num_t sda, gpio_num_t scl, i2c_port_num_t port,
              const uint8_t* expected, size_t expectedCount) {
    char part[64];

    if (!pins::assigned(sda) || !pins::assigned(scl)) {
        for (size_t i = 0; i < expectedCount; i++) {
            snprintf(part, sizeof part, "%s (0x%02X)", nameOf(expected[i]), expected[i]);
            report(S::Skip, part, "I2C %s pins not assigned", bus);
        }
        return;
    }

    // Both lines idle high (pulled up). Low means a short to ground or a device holding the line.
    gpio_config_t in{};
    in.pin_bit_mask = (1ULL << sda) | (1ULL << scl);
    in.mode = GPIO_MODE_INPUT;
    in.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&in);
    vTaskDelay(pdMS_TO_TICKS(2));
    const bool sdaHigh = gpio_get_level(sda) != 0;
    const bool sclHigh = gpio_get_level(scl) != 0;
    snprintf(part, sizeof part, "I2C %s lines", bus);
    if (sdaHigh && sclHigh) {
        report(S::Ok, part, "SDA %d and SCL %d idle high", int(sda), int(scl));
    } else {
        report(S::Fail, part, "%s%sstuck low (short to ground, or a device is holding the line)",
               sdaHigh ? "" : "SDA ", sclHigh ? "" : "SCL ");
    }

    i2c_master_bus_config_t cfg{};
    cfg.i2c_port = port;
    cfg.sda_io_num = sda;
    cfg.scl_io_num = scl;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t handle{};
    const esp_err_t e = i2c_new_master_bus(&cfg, &handle);
    if (e != ESP_OK) {
        for (size_t i = 0; i < expectedCount; i++) {
            snprintf(part, sizeof part, "%s (0x%02X)", nameOf(expected[i]), expected[i]);
            report(S::Fail, part, "bus did not start: %s", esp_err_to_name(e));
        }
        return;
    }

    bool seen[128] = {};
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        seen[addr] = (i2c_master_probe(handle, addr, 20) == ESP_OK);
    }
    i2c_del_master_bus(handle);

    for (size_t i = 0; i < expectedCount; i++) {
        const uint8_t addr = expected[i];
        snprintf(part, sizeof part, "%s (0x%02X)", nameOf(addr), addr);
        if (seen[addr]) {
            report(S::Ok, part, "answered on I2C %s", bus);
        } else {
            report(S::Fail, part, "no answer on I2C %s: check SDA/SCL (not swapped?), 3V3 and ground at the part", bus);
        }
    }

    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        if (!seen[addr]) continue;
        bool wanted = false;
        for (size_t i = 0; i < expectedCount; i++) wanted |= (expected[i] == addr);
        if (!wanted) {
            snprintf(part, sizeof part, "I2C %s 0x%02X", bus, addr);
            report(S::Info, part, "also answered: %s", nameOf(addr));
        }
    }
}

// ------------------------------------------------------------------ HC-SR04

void checkSonar(const char* name, gpio_num_t trig, gpio_num_t echo) {
    if (!pins::assigned(trig) || !pins::assigned(echo)) {
        report(S::Skip, name, "pins not assigned");
        return;
    }

    gpio_config_t out{};
    out.pin_bit_mask = 1ULL << trig;
    out.mode = GPIO_MODE_OUTPUT;
    gpio_config(&out);
    gpio_set_level(trig, 0);

    gpio_config_t in{};
    in.pin_bit_mask = 1ULL << echo;
    in.mode = GPIO_MODE_INPUT;
    in.pull_down_en = GPIO_PULLDOWN_ENABLE;   // a floating echo wire then reads low, not random
    gpio_config(&in);

    vTaskDelay(pdMS_TO_TICKS(60));            // let any earlier ping die away

    gpio_set_level(trig, 1);
    esp_rom_delay_us(10);
    gpio_set_level(trig, 0);

    // Echo goes high while the sound is out and back (about 38 ms if nothing is in range).
    const int64_t start = esp_timer_get_time();
    int64_t rise = 0, fall = 0;
    while (esp_timer_get_time() - start < 50'000) {
        const int level = gpio_get_level(echo);
        const int64_t now = esp_timer_get_time();
        if (rise == 0) {
            if (level) rise = now;
        } else if (!level) {
            fall = now;
            break;
        }
    }

    if (rise == 0) {
        report(S::Fail, name, "no echo: check 5V on VCC, trig on GPIO %d, echo on GPIO %d (through a level shifter)",
               int(trig), int(echo));
    } else if (fall == 0) {
        report(S::Fail, name, "echo went high and stayed high: wiring or level shifter problem");
    } else {
        const long long width = fall - rise;
        if (width > 30'000) {
            report(S::Ok, name, "echo seen, nothing in range (pulse %lld us)", width);
        } else {
            report(S::Ok, name, "echo seen, about %.0f cm (pulse %lld us)",
                   devices::cmFromEchoUs(static_cast<uint32_t>(width)), width);
        }
    }
}

// ------------------------------------------------------------------ RX8R (SBUS / S.Port)

volatile uint32_t gEdges = 0;

void IRAM_ATTR onEdge(void*) {
    gEdges = gEdges + 1;
}

// Counts level changes on a pin for `ms` milliseconds. A pulled-down pin with nothing driving it
// stays quiet, so any edges mean a real signal is arriving.
int32_t countEdges(gpio_num_t pin, int ms) {
    gpio_config_t in{};
    in.pin_bit_mask = 1ULL << pin;
    in.mode = GPIO_MODE_INPUT;
    in.pull_down_en = GPIO_PULLDOWN_ENABLE;
    in.intr_type = GPIO_INTR_ANYEDGE;
    gpio_config(&in);

    const esp_err_t e = gpio_install_isr_service(0);   // already installed is fine
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return -1;

    gEdges = 0;
    gpio_isr_handler_add(pin, &onEdge, nullptr);
    vTaskDelay(pdMS_TO_TICKS(ms));
    gpio_isr_handler_remove(pin);
    gpio_set_intr_type(pin, GPIO_INTR_DISABLE);
    return static_cast<int32_t>(gEdges);
}

void checkSignalPin(const char* name, gpio_num_t pin, const char* hintIfSilent) {
    if (!pins::assigned(pin)) {
        report(S::Skip, name, "pin not assigned");
        return;
    }
    const int32_t edges = countEdges(pin, 500);
    if (edges < 0) {
        report(S::Fail, name, "could not watch GPIO %d", int(pin));
    } else if (edges >= 10) {
        report(S::Ok, name, "signal present on GPIO %d (%ld edges in 0.5 s)", int(pin), long(edges));
    } else {
        report(S::Fail, name, "no signal on GPIO %d. %s", int(pin), hintIfSilent);
    }
}

// ------------------------------------------------------------------ SD card

void checkSd() {
    const char* part = "SD card (SPI)";
    if (!pins::assigned(pins::SdCs) || !pins::assigned(pins::SdMosi) ||
        !pins::assigned(pins::SdMiso) || !pins::assigned(pins::SdSck)) {
        report(S::Skip, part, "pins not assigned");
        return;
    }

    if (pins::assigned(pins::SdCd)) {
        gpio_config_t cd{};
        cd.pin_bit_mask = 1ULL << pins::SdCd;
        cd.mode = GPIO_MODE_INPUT;
        cd.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_config(&cd);
        vTaskDelay(pdMS_TO_TICKS(5));
        report(S::Info, "SD card-detect (optional)", "reads %s (changes when a card goes in or out)",
               gpio_get_level(pins::SdCd) ? "high" : "low");
    }

    gpio_config_t cs{};
    cs.pin_bit_mask = 1ULL << pins::SdCs;
    cs.mode = GPIO_MODE_OUTPUT;
    gpio_config(&cs);
    gpio_set_level(pins::SdCs, 1);

    spi_bus_config_t bus{};
    bus.mosi_io_num = pins::SdMosi;
    bus.miso_io_num = pins::SdMiso;
    bus.sclk_io_num = pins::SdSck;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 32;
    esp_err_t e = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED);
    if (e != ESP_OK) {
        report(S::Fail, part, "could not start SPI: %s", esp_err_to_name(e));
        return;
    }

    spi_device_interface_config_t dev{};
    dev.clock_speed_hz = 400'000;   // a card must be started at 400 kHz or slower
    dev.mode = 0;
    dev.spics_io_num = -1;          // CS is toggled by hand below
    dev.queue_size = 1;
    spi_device_handle_t h{};
    e = spi_bus_add_device(SPI2_HOST, &dev, &h);
    if (e != ESP_OK) {
        report(S::Fail, part, "could not add the SPI device: %s", esp_err_to_name(e));
        spi_bus_free(SPI2_HOST);
        return;
    }

    alignas(4) uint8_t tx[16];
    alignas(4) uint8_t rx[16];
    auto transfer = [&](size_t bytes) {
        spi_transaction_t t{};
        t.length = bytes * 8;
        t.tx_buffer = tx;
        t.rx_buffer = rx;
        return spi_device_polling_transmit(h, &t);
    };

    // 80 clock pulses with CS high wake the card up.
    for (auto& b : tx) b = 0xFF;
    transfer(10);

    // CMD0 ("go idle") with its fixed checksum. An SD card answers 0x01.
    int r1 = -1;
    for (int attempt = 0; attempt < 3 && r1 != 0x01; attempt++) {
        const uint8_t cmd0[6] = {0x40, 0x00, 0x00, 0x00, 0x00, 0x95};
        for (auto& b : tx) b = 0xFF;
        for (size_t i = 0; i < sizeof cmd0; i++) tx[i] = cmd0[i];
        gpio_set_level(pins::SdCs, 0);
        transfer(16);
        gpio_set_level(pins::SdCs, 1);
        r1 = -1;
        for (size_t i = sizeof cmd0; i < 16; i++) {
            if (rx[i] != 0xFF) { r1 = rx[i]; break; }
        }
    }

    if (r1 == 0x01) {
        report(S::Ok, part, "card answered");
    } else if (r1 < 0) {
        report(S::Fail, part, "no answer: card inserted? VCC on 3V3? CS/DI/DO/SCK on the right pins (DI/DO not swapped)?");
    } else {
        report(S::Fail, part, "odd answer 0x%02X: something is connected but it does not behave like an SD card", r1);
    }

    spi_bus_remove_device(h);
    spi_bus_free(SPI2_HOST);
}

// ------------------------------------------------------------------ overview

void printPins() {
    printf("\n########## Brain pin check ##########\n");
    printf("I2C A   SDA %d  SCL %d\n", int(pins::I2cASda), int(pins::I2cAScl));
    printf("I2C B   SDA %d  SCL %d\n", int(pins::I2cBSda), int(pins::I2cBScl));
    printf("SBUS RX %d   S.Port %d\n", int(pins::SbusRx), int(pins::SportTx));
    printf("HC-SR04 front  trig %d  echo %d\n", int(pins::UsFrontTrig), int(pins::UsFrontEcho));
    printf("SD  CS %d  DI %d  DO %d  SCK %d  CD %d\n", int(pins::SdCs), int(pins::SdMosi),
           int(pins::SdMiso), int(pins::SdSck), int(pins::SdCd));
}

} // namespace

void run() {
    vTaskDelay(pdMS_TO_TICKS(1500));   // let the serial monitor connect
    printPins();
    printMac();

    for (int round = 1;; round++) {
        gOk = gFail = gSkip = 0;
        printf("\n---- round %d ----\n", round);

        checkI2c("A", pins::I2cASda, pins::I2cAScl, ports::I2cA, kExpectedA, sizeof kExpectedA);
        checkI2c("B", pins::I2cBSda, pins::I2cBScl, ports::I2cB, kExpectedB, sizeof kExpectedB);
        checkSonar("HC-SR04 front", pins::UsFrontTrig, pins::UsFrontEcho);
        checkSignalPin("RX8R SBUS", pins::SbusRx,
                       "Receiver powered? SBUS wire on this pin? (some receivers stay quiet until bound)");
        checkSignalPin("RX8R S.Port", pins::SportTx,
                       "S.Port may stay quiet until the receiver is bound and telemetry is on");
        checkSd();

        printf("  => %d found, %d NOT found, %d skipped\n", gOk, gFail, gSkip);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

} // namespace brain::selftest

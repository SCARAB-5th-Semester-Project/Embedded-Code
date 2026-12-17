#include "BusSweep.h"

#include <cstdio>

#include "DriveSetup.hpp"
#include "SharedI2C.h"
#include "SoftI2C.h"
#include "tempConfig.hpp"

namespace {

constexpr uint8_t FIRST = 0x08;
constexpr uint8_t LAST = 0x77;
constexpr uint8_t WHO_AM_I = 0x75;

constexpr gpio_num_t pin(uint8_t number) { return static_cast<gpio_num_t>(number); }

const char* imuName(uint8_t id) {
    switch (id) {
        case 0x68: return "MPU-6050";
        case 0x70: return "MPU-6500";
        case 0x71: return "MPU-9250";
        case 0x73: return "MPU-9255";
        case 0x98: return "ICM-20689 type";
        default:   return nullptr;
    }
}

// Collects one line of text
struct Line {
    char text[320];
    size_t used = 0;

    template <typename... Values>
    void add(const char* format, Values... values) {
        const int length = std::snprintf(text + used, sizeof(text) - used, format, values...);
        if (length > 0) {
            used = min(used + static_cast<size_t>(length), sizeof(text) - 1);
        }
    }
};

enum class Answer { None, Device, Stuck }; // Stuck: the bus itself doesn't work, no point in going on

// `probe(address)`: does anything answer. `readId(address, id)`: read the WHO_AM_I register.
// Returns how many devices were found.
template <typename Probe, typename ReadId>
int sweep(Line& line, char bus, Probe probe, ReadId readId) {
    int found = 0;
    for (uint8_t address = FIRST; address <= LAST; ++address) {
        const Answer answer = probe(address);
        if (answer == Answer::Stuck) {
            line.add("%sBUS STUCK, a line is held low (short, or a device without power)", found == 0 ? "" : ", then ");
            return found;
        }
        if (answer == Answer::None) {
            continue;
        }
        const char* name = "unknown device";
        char expected = 0; // the bus where the code looks for it
        char detail[24] = "";
        if (address == 0x36) {
            name = "encoder AS5600";
            expected = 'A';
        } else if (address == 0x3C) {
            name = "OLED";
            expected = 'C';
        } else if (address >= 0x38 && address <= 0x3F) {
            name = "buttons/DIP PCF8574";
            expected = 'C';
        } else if (address == 0x42) {
            name = "GPS";
            expected = 'C';
        } else if (address == 0x57) {
            name = "memory chip on the clock module";
        } else if (address >= 0x48 && address <= 0x4F) {
            name = "temperature sensor LM75 type";
        } else if (address == 0x68 || address == 0x69) {
            uint8_t id = 0;
            const bool read = readId(address, id);
            if (read && imuName(id) != nullptr) {
                name = "IMU";
                expected = 'A';
                std::snprintf(detail, sizeof(detail), " %s", imuName(id));
            } else {
                name = address == 0x68 ? "clock DS3231, or an unknown IMU" : "unknown IMU";
                expected = address == 0x68 ? 'C' : 'A';
                std::snprintf(detail, sizeof(detail), " (id 0x%02X)", static_cast<unsigned int>(id));
            }
        }
        line.add("%s0x%02X %s%s", found == 0 ? "" : ", ", static_cast<unsigned int>(address), name, detail);
        if (expected != 0 && expected != bus) {
            line.add(" [!! the code looks for this on bus %c]", expected);
        }
        ++found;
    }
    if (found == 0) {
        line.add("nothing answers");
    }
    return found;
}

Answer toAnswer(esp_err_t err) {
    return err == ESP_OK ? Answer::Device : err == ESP_ERR_TIMEOUT ? Answer::Stuck : Answer::None;
}

int sweepSoft(Line& line, char bus, SoftI2C& wires) {
    return sweep(line, bus,
                 [&](uint8_t address) { return toAnswer(wires.probe(address)); },
                 [&](uint8_t address, uint8_t& id) {
                     return wires.readRegisters(address, WHO_AM_I, {&id, 1}) == ESP_OK;
                 });
}

// The chip's own pull-down is weak (~45 kOhm). A line with a real pull-up resistor stays high against it.
bool pulledUp(gpio_num_t line) {
    gpio_reset_pin(line);
    gpio_set_direction(line, GPIO_MODE_INPUT);
    gpio_set_pull_mode(line, GPIO_PULLDOWN_ONLY);
    delay(2);
    return gpio_get_level(line) == 1;
}

void bootSweep(Print& out, char bus, gpio_num_t sda, gpio_num_t scl) {
    Line line;
    line.add("SWEEP bus %c (SDA GPIO%d, SCL GPIO%d): ", bus, static_cast<int>(sda), static_cast<int>(scl));

    const bool sdaUp = pulledUp(sda);
    const bool sclUp = pulledUp(scl);
    if (sdaUp && sclUp) {
        line.add("pull-ups ok | ");
    } else {
        line.add("NO PULL-UP on %s (resistor missing, no power, or shorted to GND) | ",
                 !sdaUp && !sclUp ? "SDA and SCL" : !sdaUp ? "SDA" : "SCL");
    }

    int found = 0;
    {
        SoftI2C wires(sda, scl);
        wires.begin();
        delay(1);
        found = sweepSoft(line, bus, wires);
        wires.end();
    }
    out.println(line.text);

    if (found == 0) {
        SoftI2C swapped(scl, sda);
        swapped.begin();
        delay(1);
        Line other;
        other.add("SWEEP bus %c: SDA AND SCL ARE SWAPPED, the other way around it finds: ", bus);
        if (sweepSoft(other, bus, swapped) > 0) {
            out.println(other.text);
        }
        swapped.end();
    }
}

} // namespace

namespace BusSweep {

void atBoot(Print& out) {
    bootSweep(out, 'A', pin(tempConfig::BUS_A_SDA_PIN), pin(tempConfig::BUS_A_SCL_PIN));
    bootSweep(out, 'B', pin(tempConfig::BUS_B_SDA_PIN), pin(tempConfig::BUS_B_SCL_PIN));
    bootSweep(out, 'C', pin(tempConfig::BUS_C_SDA_PIN), pin(tempConfig::BUS_C_SCL_PIN));
}

void repeat(Print& out) {
    if (!drive::driveReady()) {
        Line line;
        line.add("SWEEP bus A: ");
        if (drive::physical::I2CBus* bus = SharedI2C::busA()) {
            const auto read = [bus](uint8_t address, uint8_t reg, uint8_t& value) -> esp_err_t {
                auto device = bus->addDevice(address, 100'000);
                return device ? device->readRegisters(reg, {&value, 1}) : device.error();
            };
            sweep(line, 'A',
                  [&](uint8_t address) { uint8_t unused = 0; return toAnswer(read(address, 0x00, unused)); },
                  [&](uint8_t address, uint8_t& id) { return read(address, WHO_AM_I, id) == ESP_OK; });
        } else {
            line.add("not running");
        }
        out.println(line.text);
    }

    {
        static SoftI2C wires(pin(tempConfig::BUS_B_SDA_PIN), pin(tempConfig::BUS_B_SCL_PIN));
        wires.begin();
        Line line;
        line.add("SWEEP bus B: ");
        sweepSoft(line, 'B', wires);
        out.println(line.text);
    }

    TwoWire& wire = SharedI2C::busC();
    Line line;
    line.add("SWEEP bus C: ");
    sweep(line, 'C',
          [&](uint8_t address) {
              wire.beginTransmission(address);
              const uint8_t result = wire.endTransmission(); // 5 = timeout
              return result == 0 ? Answer::Device : result == 5 ? Answer::Stuck : Answer::None;
          },
          [&](uint8_t address, uint8_t& id) {
              wire.beginTransmission(address);
              wire.write(WHO_AM_I);
              if (wire.endTransmission(false) != 0 || wire.requestFrom(address, static_cast<uint8_t>(1)) != 1) {
                  return false;
              }
              id = static_cast<uint8_t>(wire.read());
              return true;
          });
    out.println(line.text);
}

} // namespace BusSweep

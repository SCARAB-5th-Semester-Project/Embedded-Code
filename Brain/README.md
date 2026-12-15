# Brain (Main MCU) firmware

ESP-IDF project for the brain board (ESP32-S3). Right now it is the **hardware layer**: every pin and
address by name, and one `Brain` object that reads each part with one call. Tasks, CAN and ESP-NOW
build on top of this later.

## Layout
```
Brain/
  include/BoardPins.hpp      every pin, UART/I2C port, I2C address, PCF8574 bit. Change pins HERE only.
  include/Brain.hpp          the easy API: board.boardTempC(), board.headingDeg(), board.gps(), ...
  src/Brain.cpp              starts each part, skips the ones without pins, logs what came up
  src/main.cpp               bring-up demo: prints every reading twice a second
  include/Devices/           one small driver per chip
    HcSr04                   ultrasonic distance (GPIO + interrupt timing)
    Mmc34160                 compass, the chip on the PMOD CMPS2
    Ds3231                   real-time clock
    Pcf8574                  I/O expander (DIP switches + status LEDs)
    SamM10Q                  GPS over I2C, NMEA text -> position fix
    Portable.hpp             plain math (BCD, echo time -> cm, heading), no ESP-IDF
  test/test_portable.cpp     PC tests for the plain parts
```

**Reused, not rewritten:**
- `../Drive/`: `I2CBus`, `I2CDevice`, `LM75A` (board temperature), and the `RegisterDevice` concept from `Concepts.hpp`.
  The new drivers follow the same pattern (templated on the register transport, `std::expected`).
- `../SbusDecoder/`: the RC receiver (now with an ESP-IDF `SbusReceiver.h`).

So this folder **only builds when `Drive/` and `SbusDecoder/` are in the same checkout**.
The portable NMEA parser is shared from `../lib/NmeaParser/`.

## Using it
```cpp
#include "Brain.hpp"

static brain::Brain board;
board.begin();                          // logs e.g. "busA up  busB up | temp up  compass up ... | rc --"

if (auto t = board.boardTempC()) printf("%.1f C\n", *t);
else printf("temp failed: %s\n", esp_err_to_name(t.error()));

auto fix = board.gps();                 // check fix->valid before trusting the position
board.setLed(0, true);
if (auto* rc = board.rc()) { rc->update(); float x = rc->decoder.axis(1); }
```
Every read returns the value or an `esp_err_t`. A part that didn't come up returns
`ESP_ERR_INVALID_STATE` instead of crashing. Not thread-safe yet: one task, or a mutex around it.

## Pins
Most pins are still `GPIO_NUM_NC` (not decided). `begin()` skips those parts and says so in the log,
so the board can be tested part by part as pins get fixed. Search `TODO pin` in `BoardPins.hpp`.

## Build / flash / monitor
Open the `Brain` folder in VS Code with PlatformIO, or:
```
pio run                 # build
pio run -t upload       # flash over the USB-UART (MCP2221A)
pio device monitor      # logs at 115200
```

## Tests on a PC
```
g++ -std=c++17 -Wall -Wextra -Iinclude/Devices -I../lib/NmeaParser/src test/test_portable.cpp ../lib/NmeaParser/src/NmeaParser.cpp -o test_portable
./test_portable
```

## Not verified on hardware yet
Everything compiles (ESP-IDF 6.1, no warnings) and the plain parts pass their tests, but nothing has run on
the board. Check these first when parts are wired:
- **Compass**: register map and SET/RESET sequence taken from the MMC34160PJ datasheet. Heading assumes
  the sensor is level and has no hard-iron calibration yet.
- **GPS**: assumes the M10 outputs NMEA on I2C by default (no configuration is written).
- **Board temp**: Drive's `LM75A::create()` checks a product ID register. If the brain's LM75 is a
  different variant without it, `create()` will report "not found".
- **PCF8574**: which pins are DIP vs LED, and active-low, are placeholders (`brain::expander`).
- **Flash size**: the build assumes 2 MB. The drive board's module (WROOM-1U-N16R2) has 16 MB. Set the real
  size once the brain's module is confirmed.

Not in here yet: OLED (driver exists on `main`, Arduino), microSD, CAN, S.Port telemetry, ESP-NOW.

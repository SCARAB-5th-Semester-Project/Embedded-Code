# Brain (Main MCU) firmware

ESP-IDF project for the brain board (ESP32-S3). It has the **hardware layer** (every pin and address by name,
one `Brain` object that reads each part with one call), a **live view** on the serial monitor, **telemetry to the
radio** (S.Port) and the **drive link** (RC sticks -> arm/safety -> mixer -> messages to a drive over ESP-NOW;
CAN replaces ESP-NOW later). The real task structure (remote / navigation / proximity / comms / logger tasks) is
still to come.

## Layout
```
Brain/
  include/BoardPins.hpp      every pin, UART/I2C port, I2C address, PCF8574 bit. Change pins HERE only.
  include/Brain.hpp          the easy API: board.boardTempC(), board.headingDeg(), board.gps(), ...
  src/Brain.cpp              starts each part, skips the ones without pins, logs what came up
  src/main.cpp               live view (once a second), telemetry feed, 50 Hz drive commands
  include/Commander.hpp      RC sticks -> throttle / turn / armed, with the safety rules (src/Commander.cpp)
  include/Telemetry.hpp      values -> S.Port sensors on the radio (src/Telemetry.cpp)
  include/SelfTest.hpp       pin check build (src/SelfTest.cpp)
  include/DeviceInfo.hpp     prints the MAC address
  include/Devices/           one small driver per chip
    HcSr04                   ultrasonic distance (GPIO + interrupt timing)
    Mmc34160                 compass, the chip on the PMOD CMPS2
    Ds3231                   real-time clock
    Pcf8574                  I/O expander (DIP switches + status LEDs)
    SamM10Q + NmeaParser     GPS over I2C, NMEA text -> position fix
    Portable.hpp             plain math (BCD, echo time -> cm, heading), no ESP-IDF
  test/test_portable.cpp     PC tests for the plain parts
```

**Reused, not rewritten:**
- `../Drive/`: `I2CBus`, `I2CDevice`, `LM75A` (board temperature), and the `RegisterDevice` concept from `Concepts.hpp`.
  The new drivers follow the same pattern (templated on the register transport, `std::expected`).
- `../SbusDecoder/`: the RC receiver (now with an ESP-IDF `SbusReceiver.h`).
- `../SportTelemetry/`: S.Port telemetry back to the radio (`Telemetry.hpp` wraps it).
- `../DriveLink/`: the messages to the drive, the track mixer and the drive-side watchdog (ESP-NOW now, CAN later).

So this folder **only builds when `Drive/`, `SbusDecoder/`, `SportTelemetry/` and `DriveLink/` are in the same checkout**
(a build-time dependency only: the flashed binary is self-contained).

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
Prototype wiring (ESP32-S3 dev board), all in `BoardPins.hpp`. Confirm them again for the PCB.

| Part | Pins |
|---|---|
| I2C bus A: compass 0x30, RTC 0x68 (OLED 0x3C and expander 0x38 not wired) | SDA 17, SCL 18 |
| I2C bus B: GPS 0x42 (LM75 board temp 0x48 not wired) | SDA 15, SCL 16 |
| RC receiver SBUS (RX8R **SBUS OUT**, UART inverts in hardware) | RX 4 |
| RC receiver S.Port (single wire, half duplex) | 5 |
| Ultrasonic front (HC-SR04; Echo is 5 V, needs a divider or level shifter for 3.3 V) | Trig 6, Echo 7 |
| microSD (SPI) | CS 10, MOSI 11, SCK 12, MISO 13, CD 14 |

Not assigned yet (`GPIO_NUM_NC`): back ultrasonic, CAN, GPS reset / interrupt / PPS, RTC INT.
**GPS TIMEPULSE is tied to SAFEBOOT_N** (design note): keep that GPIO an input with no pull-down, never drive it.
`begin()` skips parts without pins and says so in the log. Search `TODO pin` in `BoardPins.hpp`.
Avoid on the S3: USB 19/20, UART0 43/44, JTAG 39-42, strapping 0/3/45/46, flash 26-32, PSRAM 33-37 (N16R2).

### Wiring rules that cost time
- **All grounds common.** The RX8R, the ESP and every sensor must share ground. With the receiver's ground separate
  the SBUS pin read noise (about 55 junk bytes a second instead of a 25-byte frame every 9 ms).
- **RX8R Pro needs 3.5-10 V** (5 V). From the ESP's 3V3 it stays silent. Its signals are 3.3 V.
- **Use SBUS OUT**, not one of the numbered PWM rows 1-8 (a servo pulse every ~18 ms shows up as ~55 junk bytes a second)
  and not SBUS IN (the redundancy input).
- The receiver must be **bound to the radio and the radio on**, or it sends failsafe frames, which the decoder rejects.

## Build / flash / monitor
Open the `Brain` folder in VS Code with PlatformIO, or:
```
pio run                 # build
pio run -t upload       # flash over the USB-UART (MCP2221A)
pio device monitor      # logs at 115200
```

## Live view and telemetry (default build)
The normal build prints everything once a second: temperature, compass, clock, GPS, both distance sensors,
all 16 RC channels and the S.Port status. A part that fails prints why instead of staying silent
(`not up` = it never started). The MAC address is printed at boot (press RESET with the monitor open).

What the lines mean when something is wrong:
- `rc  bytes in N  parser ...  last 25: ...` raw bytes on the SBUS pin. 0 = nothing arrives (ground, pin, power).
  Bytes but never `0F ... 00` = wrong pin type or radio not bound. `0F ... 00` and `locked` = good (about 2750 bytes a second).
- `s.port  polled IDs: 0:n ... 13:n(us)` which IDs the receiver polls (ours is 13), `we sent (8 bytes)` the exact reply
  (`10 | appId lo | appId hi | value x4 | checksum`). `bad bits` must stay 0.
- `drive ... throttle +0.50 (forward)  turn -0.30 (right) -> left track  right track`: sticks first, then the two track
  values. The tracks mix: forward + sideways changes both.
- `esp-now sent / failed / drive replies`: the link to the drive.

Sent to the radio over S.Port (Telemetry page -> "Discover new sensors", again after changes):

| Sensor | Value |
|---|---|
| Tmp1 | compass heading, whole degrees |
| Tmp2 | front distance, whole cm |
| AccX / AccY / AccZ | compass field x / y / z in 0.01 gauss (the radio says "g", ignore) |
| Fuel | GPS satellites in view (updates without a fix) |
| RPM | uptime in seconds |
| GPS | position, altitude, speed, course (only with a fix) |

The S.Port answer is bit-banged on **core 1** with interrupts off ~2.5 ms per answer: nothing time-critical may share
that core, and the Wi-Fi tasks (ESP-NOW) stay on core 0. If you see "task watchdog ... IDLE1" messages, delete the
generated `sdkconfig.*` files in this folder once so the `sdkconfig.defaults` line takes effect.
`vTaskDelay(pdMS_TO_TICKS(n))` with n under 10 is **0 ticks** at the default 100 Hz tick: use `vTaskDelay(1)` at minimum,
otherwise the loop never yields and the idle watchdog fires.

## Remote control and the drive link
`Commander` turns the radio into a drive request. Channel plan (model slot 08 "SCARAB"):
CH1 right stick left/right = turn, CH2 right stick up/down = throttle, CH3 SH (spring-loaded) = arm, CH4-8 free.
- Starts **disarmed**. A press of SH arms, only with the link up and the throttle centred. Another press disarms.
- No link or failsafe -> zeros and disarmed. Not armed -> zeros whatever the sticks do.
- `w` is positive for a LEFT turn (design notes), so stick-right gives a negative `w`.
- If a direction is wrong, flip `invertThrottle` / `invertTurn` in `mixCfg` in `main.cpp`.

`main.cpp` sends a command every 20 ms (50 Hz) even when nothing changes (silence must always mean "broken"). It goes
through `drivelink::Transport`: ESP-NOW to one board now (`kDriveMac` in `main.cpp`, no argument = broadcast),
CAN later. The other end for testing is `../DriveTest/` on a second ESP. Details in `../DriveLink/README.md`.

## Pin check (selftest)
```
pio run -e selftest -t upload
pio device monitor
```
Checks every wired part and prints `[ OK ]` or `[FAIL]` for each, then repeats every few seconds, so you can
wiggle a wire and watch it change: I2C lines and devices (compass, RTC, GPS), HC-SR04 echo, signal on the SBUS and
S.Port pins, and the SD card. Edit the expected-device lists in `src/SelfTest.cpp` as parts get wired.
It replaces the normal demo in that build; the default environment still runs the demo.

## Tests on a PC
```
g++ -std=c++17 -Wall -Wextra -Iinclude/Devices test/test_portable.cpp src/Devices/NmeaParser.cpp -o test_portable
./test_portable
```

## Verified on hardware (prototype, 2026-12-09)
- I2C: compass (0x30), RTC (0x68) on bus A, GPS (0x42) on bus B. GPS talks, no fix yet (needs sky view).
- Front ultrasonic reads (jumps between two distances in a cluttered room: needs a median filter, see below).
- SBUS: 16 channels decode, `locked`, 0 rejected frames. S.Port: linked, answered, `bad bits 0`, sensors show on the Taranis.
- ESP-NOW commands to the `DriveTest` board, replies back; arm / disarm and the stop-on-silence rule work.
- Compass heading is plausible but **uncalibrated** (no hard-iron offset, assumes level).

## Not verified / not done
- **RTC** has lost power (reads 2000-01-01): set it, e.g. from the GPS once there is a fix.
- **Board temp (LM75), expander (PCF8574), back ultrasonic, OLED, CAN, status LEDs**: not wired yet.
- **SD card**: only probed (needs a card); the logger is not written.
- **Flash size**: the build header says 8 MB, the chip has 16 MB (harmless warning).
- **GPS**: assumes the M10 outputs NMEA on I2C by default (no configuration is written).
- Brain still runs one loop: the ultrasonic read blocks ~30 ms every 250 ms, so command sending should move into its own
  `commsTask`. Sensor reads need timeouts, retries and a **stale flag** (design notes section 5), calibration is missing
  (compass offset, RC centres/endpoints, ultrasonic median filter), `DriveStatus` is not carried in the drive's reply yet.

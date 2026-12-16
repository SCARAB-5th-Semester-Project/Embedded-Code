# SportTelemetry

Sends values back to the radio over FrSky **S.Port** (Smart Port): the Taranis shows them as sensors.
Written for the SCARAB project next to `SbusDecoder` (SBUS = radio -> robot, this = robot -> radio).
Base only: you give it numbers, it answers the receiver. No GPS maths, no simulated values.

- **Core** (`SportFrame`): plain C++11, no hardware. Builds the frame and checksum. Tests run on a PC.
- **`SportSensor.h/.cpp`**: ESP-IDF class that listens for the receiver's polls on one pin and answers
  them (only compiled on ESP-IDF).

## How S.Port works, in short
The receiver is the master. About every 12 ms it sends `0x7E` + one poll ID byte (a physical sensor ID,
0..27). A sensor answers only when its own ID is polled, with one 8-byte frame:
`0x10 | appId (2) | value (4, little endian) | checksum`. The radio names the sensor from `appId`.
Until we answer, the receiver walks all 28 IDs (about 336 ms per round). Once it gets an answer it polls
us about every 24 ms, so a value can be refreshed ~40 times a second. All of it is one wire,
57600 baud, 8N1, **inverted** (idle low, start bit high).

## Use it from an ESP-IDF (PlatformIO) project
Add `src/` to the include path and compile `SportFrame.cpp` and `SportSensor.cpp` with the project
(for the Brain: `-I../SportTelemetry/src` in `build_flags`, and the two `.cpp` files in
`shared_sources` in `src/CMakeLists.txt`). Then:

```cpp
#include "SportSensor.h"

static sport::Sensor tm;

tm.begin(GPIO_NUM_x, 13);                          // the S.Port wire, physical ID 13 (poll byte 0x0D)
int temp = tm.addSlot(sport::appid::Temp1);        // one slot per value; before service() starts
tm.set(temp, 1234);                                // any task, any time

// in its own task, pinned to its own core:
for (;;) tm.service();                             // waits for the next poll, answers if it is ours
```
`tm.linked()` is true once the receiver polls our ID fast (= it accepted us). `tm.stats()` gives poll /
answer counters and `badWireBits` (should stay 0). Full example: `examples/BasicSend/main.cpp`.
In the radio: Telemetry page -> **Discover new sensors** (again after adding a slot).

### Slots and values
- `addSlot(appId)` then `set(slot, value)`. Slots are answered round robin, one per poll of our ID, so
  with N slots each refreshes every N x 24 ms. Slots never `set()` are skipped. If nothing was set yet
  we answer with the "nothing to report" frame, so the receiver still sees us.
- `sport::appid::` has the IDs checked so far: `Temp1`, `Temp2` (plain numbers), `GpsLatLon`, `GpsAlt`,
  `GpsSpeed`, `GpsCourse`. Any other 16-bit ID works; the radio shows it as an unnamed sensor.
- The value is a raw 32-bit number. The radio applies the unit and scaling of the ID. For GPS the
  value has its own packing (latitude/longitude: degrees x 60 x 10000 in 30 bits, bit 30 = negative,
  bit 31 = longitude). `sport::value::` has a function for each ID that does the scaling.
- `clear(slot)` stops sending a slot, so the radio shows it as lost instead of an old number.
- Use a physical ID that no real sensor on the model uses (13 and 2 are fine for us).

## Wiring
Receiver Smart Port signal -> one GPIO, common GND. On the bench (Arduino Nano ESP32, RX8R-Pro) that
worked **directly, no resistor, no level shifter**. On the Brain the plan is a level shifter on this
line: it must be a **bidirectional** one (BSS138 type); a one-way buffer cannot carry both directions.
The pin is a real GPIO number. Arduino board labels (`D4`) are not GPIO numbers: on the Nano ESP32 D4 is GPIO7.

## Timing rules (important)
- Our reply must start ~40 us after the poll ends. The UART peripheral cannot switch that fast, so the
  reply is bit-banged with the CPU cycle counter and the GPIO registers. The wire is read back in the
  middle of every bit we send; mismatches show up in `badWireBits`.
- `service()` disables interrupts on its core for about 2.5 ms per answered poll and busy-waits without
  yielding. Run it in a task **pinned to its own core**, and keep Wi-Fi / ESP-NOW / SD work off that core.
  On core 0 the idle task watchdog would fire.
- If the core has to be shared, sleep between `service()` calls based on what it returns. `src/Telemetry.cpp`
  does that next to the Arduino `loop()`.
- `replyDelayUs` (default 40) worked on the first try on the bench. If a receiver never goes `linked()`,
  try 100..650 (the bench sweep tried 40, 100, 160, 250, 400, 650).

## What was verified
On the bench, with the Arduino prototype of this exact logic (`Micro/src/main_combo.cpp`): RX8R-Pro in
ACCST D16 + Taranis X9D+ (OpenTX 2.2). The receiver switched to polling ID 0x0D every ~24 ms
(about 42 answers/s), 0 bad wire bits over thousands of frames, GPS values and two stick-driven values
(Tmp1/Tmp2) showed up and followed on the radio. The frame bytes in `tests/test_sport.cpp` are from that run.

## Not verified yet
- **This ESP-IDF class has not run on a board.** It compiles in the root `src` project (ESP32-S3), a bench
  run is still open. Check first: `linked()` goes true,
  `badWireBits` stays 0.
- The "nothing to report" frame comes from a protocol description; not tested against the receiver.
- The Brain's S.Port pin (`SportTx` in `BoardPins.hpp`) is still undecided, and the level shifter on it
  is untested.
- Only the Taranis X9D+ / RX8R-Pro pair was tested. ESP32-S3 pins >= 32 are handled in code, untested.

## Tests
On a PC, from this folder:
```
g++ -std=c++11 -Wall -Wextra -Isrc tests/test_sport.cpp src/SportFrame.cpp -o test_sport
./test_sport
```
Checks the frames against bytes captured on the bench (including the case where the checksum is
`0x7E` and gets stuffed as `7D 5E`) and the poll ID table.

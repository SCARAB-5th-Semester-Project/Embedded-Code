# SbusDecoder

Decodes the SBUS stream that a FrSky RX8R outputs (what a Taranis X9D+ sends it over the air)
into channels, axes and switches. Written for the SCARAB project, so the receiver can be one
component among others.

- **Core** (`SbusFrame`, `SbusParser`, `SbusDecoder`): plain C++11, no hardware calls. Builds and
  tests on a PC.
- **`SbusReceiver.h`**: ESP-IDF class that reads the SBUS pin on a UART (only compiled on ESP-IDF).

## Use it from an ESP-IDF (PlatformIO) project
Add `src/` to the include path and compile the three core `.cpp` files with the project
(the Brain project does this in its `src/CMakeLists.txt`). Then `#include "SbusReceiver.h"`.

```cpp
#include "SbusReceiver.h"

auto rc = sbus::Receiver::create(UART_NUM_1, GPIO_NUM_x);  // 100000 baud, 8E2, inverted in hardware
if (!rc) { /* rc.error() is the esp_err_t */ }
rc->decoder.startCalibration(0x0003);    // find where CH1 + CH2 rest (keep sticks untouched)

// every few ms, from a task:
rc->update();                            // never blocks
if (rc->connected()) {
  float x = rc->decoder.axis(1);         // -1..+1, deadband applied
  float y = rc->decoder.axis(2);
  bool  click = rc->decoder.on(3);       // switch with hysteresis
}
```
Full example: `examples/BasicRead/main.cpp`.
Not on ESP-IDF? Feed bytes yourself: `Parser::feed(byte)` returns true when a frame is ready,
then `Decoder::push(parser.frame(), nowMs)`. You supply the time.

## Channel numbering and our radio setup
Channels are 1..16, same as on the radio. Our model (slot 08 "SCARAB"):

| Ch  | Radio control               | Use              |
|-----|-----------------------------|------------------|
| CH1 | right stick left/right (Ail)| axis X           |
| CH2 | right stick up/down (Ele)   | axis Y           |
| CH3 | SH (spring-loaded switch)   | button (`on(3)`) |
| CH4..8 | not mapped (~992)        | free             |

## What the library does
1. **Parser**: finds 25-byte frames in the byte stream by content (0x0F ... 0x00). A frame is
   trusted only once a second aligned frame follows, because the zero padding in real frames
   can fake a frame when the stream starts mid-frame. Cost: about 2 frames (~36 ms) at startup.
2. **Decoder.push**: rejects frames with the failsafe or frame-lost flag, and frames where a
   checked channel is outside the SBUS range (`DecoderConfig::validateMask`, default CH1..CH8).
3. Median of the last 3 accepted frames per channel (removes single-frame spikes).
4. `axis()`: centre (default 992, or measured with `startCalibration`), each side scaled
   separately so the ends still reach +/-1, plus deadband (default 5%).
5. `on()`: two thresholds (1400 on / 1000 off) so a switch does not flicker. `position3()`
   for 3-position switches. `connected()` goes false after 150 ms without a good frame.

## Frame format (for reference)
100000 baud, 8E2, inverted. 25 bytes: `0x0F`, 22 bytes = 16 channels x 11 bits (LSB first, packed
back to back), flags (bit2 frame lost, bit3 failsafe), `0x00`. Values 172..1811, centre 992.
Packing repeats every 8 channels (8 x 11 bits = 11 bytes).

## Want the full explanation?
See [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md): the bit packing, every operator, a worked
trace on a real captured frame, why the mask is needed, the 8-channel repeat, and why SBUS looks like this.

## Tests
On a PC, from this folder:
```
g++ -std=c++11 -Wall -Wextra -Isrc tests/test_sbus.cpp src/SbusFrame.cpp src/SbusParser.cpp src/SbusDecoder.cpp -o test_sbus
./test_sbus
```
The tests use frames captured from the real RX8R, plus random pack/unpack round trips.

## Known limits
- **Noisy link**: our captures had many frames with corrupted bits (unmapped channels reading
  96, 224, 480, 1792...). With the default `validateMask`, about half of the frames in one capture
  were rejected. The cause of the noise is not proven (suspects: signal level, ground). If you only use CH1..CH3, set `validateMask = 0x0007` to accept more frames, but
  then corruption in the other channels goes unnoticed.
- Not tested on hardware yet: the ESP-IDF `SbusReceiver.h` compiles, but has not run on the board.
- ESP32 only: `create()` uses the ESP32 UART's hardware RX inversion. Other chips need an external inverter.
- No telemetry back to the radio (S.Port).

## Debugging a silent receiver (ESP-IDF `Receiver`)
`rc->bytesReceived()` counts every byte that arrived and `rc->lastBytes(out)` copies the last 25. A healthy RX8R Pro gives
about 2750 bytes a second (a 25-byte frame every ~9 ms) starting `0F` and ending `00`. A trickle of `00` bytes means the pin
carries a servo pulse (wrong header) or the ground is not shared. The RX8R needs 5 V, SBUS **OUT**, a common ground, and to be bound.

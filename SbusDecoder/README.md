# SbusDecoder

Decodes the SBUS stream that a FrSky RX8R outputs (what a Taranis X9D+ sends it over the air)
into channels, axes and switches. Written for the SCARAB project, so the receiver can be one
component among others.

- **Core** (`SbusFrame`, `SbusParser`, `SbusDecoder`): plain C++11, no Arduino calls. Builds and
  tests on a PC.
- **`SbusReceiver.h`**: optional Arduino/ESP32 class that reads the SBUS pin on a UART.

## Use it from a PlatformIO project
In that project's `platformio.ini`, point at the folder that contains this library:
```ini
lib_extra_dirs = C:\Users\Marcel\Desktop\Embedded-Code
```
Then `#include <SbusReceiver.h>` (or the core headers).

```cpp
#include <SbusReceiver.h>
sbus::Receiver rc(Serial1, D2);          // RX8R SBUS wire on D2

void setup() {
  rc.begin();                            // 100000 baud, 8E2, inverted (ESP32 does it in hardware)
  rc.decoder.startCalibration(0x0003);   // find where CH1 + CH2 rest (keep sticks untouched)
}
void loop() {
  rc.update();                           // call every loop
  if (rc.connected()) {
    float x = rc.decoder.axis(1);        // -1..+1, deadband applied
    float y = rc.decoder.axis(2);
    bool  click = rc.decoder.on(3);      // switch with hysteresis
  }
}
```
Not on Arduino? Feed bytes yourself: `Parser::feed(byte)` returns true when a frame is ready,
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
  were rejected. The cause of the noise is not proven (suspects: signal level, ground, no
  inverter). If you only use CH1..CH3, set `validateMask = 0x0007` to accept more frames, but
  then corruption in the other channels goes unnoticed.
- Not tested on hardware yet: `SbusReceiver.h` and the example have not been compiled for the board.
- ESP32 only: `begin()` uses the ESP32 core's hardware RX inversion. Other chips need an external inverter.
- No telemetry back to the radio (S.Port).

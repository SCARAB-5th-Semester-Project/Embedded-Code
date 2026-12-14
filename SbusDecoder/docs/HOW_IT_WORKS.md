# How SBUS decoding works (the long explanation)

This is the "why" behind `SbusFrame.cpp`. Read it once and the shifting stops looking like magic.

## 1. What actually arrives
The RX8R's SBUS pin outputs a **snapshot of every channel**, again and again, about every 18 ms
(about 55 times a second; 9 ms in high-speed mode, see section 8). It is the *state* of all
sticks, switches and knobs at that instant, not a list of commands or events.

- Move a stick, hold SH and flip another switch at the same time: all of it is in the same frame.
  Nothing is queued. Two, three or sixteen simultaneous controls arrive together.
- The receiver never says "SH was just pressed". It says "SH is high right now". Your code decides
  what counts as a press (e.g. by watching the value change between frames, or with hysteresis).
- A stationary stick still arrives every frame (992, 992, 992...).
- Taps shorter than one frame (~18 ms) could be missed. A human can't realistically make those.

Serial settings: 100000 baud, 8 data bits, even parity, 2 stop bits, **inverted** signal.

## 2. The frame (25 bytes)
```
byte 0       0x0F        start marker
bytes 1-22   16 channels x 11 bits, packed back to back (22 x 8 = 176 = 16 x 11)
byte 23      flags       bit0 digital ch17, bit1 digital ch18, bit2 frame lost, bit3 failsafe
byte 24      0x00        end marker
```
Each channel is one independent 11-bit number: 0..2047, normal range 172..1811, centre 992.
(+/-100% on the radio = 172..1811.)

## 3. Why bits, not bytes
Bytes are 8 bits, channels are 11 bits. 11 doesn't divide into 8, so channels almost never start
or end on a byte boundary. A channel usually straddles two bytes (a 11-bit channel can touch
three). Nobody split a channel on purpose; the bytes are just the container.

Picture one long tape of 176 cells, cut into 8-cell sections for shipping. The message on the
tape is written in 11-cell words. A word can start in the middle of one section and finish in
the next. To read it, you ignore the cuts and count 11 cells at a time.

- Bits are numbered from the least significant bit of byte 1, going up, then byte 2, and so on.
- CH1 = tape bits 0-10, CH2 = bits 11-21, CH3 = bits 22-32, ...
- Inside a channel, the first bit on the tape is the **least significant** bit of the number.

## 4. The operators
| Symbol | Name | What it does | Example |
|---|---|---|---|
| `0x..` | hex | number in base 16; each hex digit = exactly 4 bits | `0xE0` = `1110 0000` = 224 |
| `>> n` | shift right | slide all bits n places right, the low n bits fall off | `0b11100000 >> 5` = `0b00000111` |
| `<< n` | shift left | slide bits n places left, fill with zeros (= multiply by 2^n) | `0b101 << 3` = `0b101000` |
| `\|` | OR | glue pieces together: a result bit is 1 if either input has a 1 there | `0b1100 \| 0b0011` = `0b1111` |
| `&` | AND | keep a bit only if both inputs have a 1; with a mask of 1s it keeps those bits, zeroes the rest | `0b101101 & 0b001111` = `0b001101` |
| `0x7FF` | the mask | eleven 1s (`111 1111 1111`) | `& 0x7FF` cuts a number down to 0..2047 |

## 5. The generic loop (what `unpack()` does)
```cpp
for (int c = 0; c < 16; c++) {
  uint16_t v = 0;
  for (int i = 0; i < 11; i++, bit++)
    v |= ((raw[1 + (bit >> 3)] >> (bit & 7)) & 1) << i;
  ch[c] = v;
}
```
One bit per pass:
- `bit >> 3` = `bit / 8`: which byte the bit is in. The `1 +` skips the start byte.
- `bit & 7` = `bit % 8`: which position inside that byte.
- `>> (bit & 7)` then `& 1` isolates that single bit.
- `<< i` puts it at position `i` of the channel value (i = 0..10).
- `bit++` moves along the tape; the next channel just continues where the last one stopped.

## 6. The hand-unrolled version (closed form)
The same thing written out for the first 8 channels (b = frame bytes):
```
CH1 = (b1      | b2 << 8            ) & 0x7FF
CH2 = (b2 >> 3 | b3 << 5            ) & 0x7FF
CH3 = (b3 >> 6 | b4 << 2 | b5 << 10 ) & 0x7FF
CH4 = (b5 >> 1 | b6 << 7            ) & 0x7FF
CH5 = (b6 >> 4 | b7 << 4            ) & 0x7FF
CH6 = (b7 >> 7 | b8 << 1 | b9 << 9  ) & 0x7FF
CH7 = (b9 >> 2 | b10 << 6           ) & 0x7FF
CH8 = (b10 >> 5 | b11 << 3          ) & 0x7FF
```
Take CH2, which starts at tape bit 11 = byte 2, position 3:
- `b2 >> 3` drops the 3 bits that belong to CH1 and leaves CH2's low 5 bits.
- `b3 << 5` places byte 3 above them (it holds CH2's remaining bits).
- `| ` stitches the two pieces together, `& 0x7FF` trims to 11 bits.

### Worked trace on a real captured frame
`0F E0 23 19 2B C0 ...` -> b1=E0, b2=23, b3=19, b4=2B, b5=C0
- CH1 = `E0 | 23<<8` = `0x23E0`, `& 0x7FF` -> `0x3E0` = **992** (centre)
- CH2 = `(0x23 >> 3)` = 4, plus `(0x19 << 5)` = 800 -> **804**
- CH3 = `(0x19 >> 6)` = 0, plus `0x2B << 2` = 172, plus `0xC0 << 10` (a multiple of 2048, masked away) -> **172** (SH released)

## 7. Why the mask (the "trim")
Look at byte 3: its bottom 6 bits belong to CH2, its top 2 bits are the first two bits of CH3.
```
b3 bit:   7 6 | 5 4 3 2 1 0
          CH3 | CH2 (its top 6 bits)
```
`b3 << 5` shifts the whole byte, so CH3's two bits come along and land just above CH2's 11 bits.
With `b3 = 0xD9`:
```
b3 << 5   = 1 1011 0010 0000   (6944)
& 0x7FF   =   011 0010 0000    (800)
```
The mask removes the stranger bits. Without it, pressing SH (CH3) would change CH2, and the
cursor would jump whenever the switch moved. CH3 reads its own two bits with `b3 >> 6`.

## 8. Why it doesn't drift: the pattern repeats every 8 channels
8 channels x 11 bits = 88 bits = exactly 11 bytes. Where each channel starts:

| Channel | Start bit | Byte (from byte 1) | Position inside that byte |
|---|---|---|---|
| CH1 | 0 | 0 | 0 |
| CH2 | 11 | 1 | 3 |
| CH3 | 22 | 2 | 6 |
| CH4 | 33 | 4 | 1 |
| CH5 | 44 | 5 | 4 |
| CH6 | 55 | 6 | 7 |
| CH7 | 66 | 8 | 2 |
| CH8 | 77 | 9 | 5 |
| **CH9** | **88** | **11** | **0** (back to the start) |

The in-byte position steps by 3 each time (11 mod 8 = 3) and wraps: 0, 3, 6, 1, 4, 7, 2, 5, then 0.
So CH9-16 use the same shifts as CH1-8, just 11 bytes further along, and 16 channels fill
22 bytes exactly. Every channel has a fixed, known start, so nothing accumulates.

## 9. Why it was designed like this
SBUS is a Futaba protocol (around 2008), later supported by other brands (FrSky included). It
replaced one-PWM-wire-per-servo with a single wire carrying all channels. 11 bits (2048 steps) is
plenty of servo resolution, and 16 x 11 = 176 bits = 22 bytes fits without padding, which mattered
on small microcontrollers and a slow 100000 baud line. The odd serial settings (8E2, inverted)
probably come from the UART hardware conventions of the time (my inference, not from Futaba's
notes). Other protocols, such as CRSF, also pack channels as 11 bits.

## 10. Faster modes
Frame rate is a separate thing from the packing. A high-speed mode (9 ms instead of 18 ms) just
sends the same 25-byte frame more often; the layout is unchanged. (The RX8R PRO manual describes
a CH5/CH6 jumper before binding for this; not verified for the plain RX8R. The Taranis also has
a "Racing mode" option we have not investigated.)

## 11. Reading only some channels
You can decode just CH1-8 and ignore the rest, but the receiver still sends all 25 bytes, and
the parser has to read all of them to stay in sync. In our captures, bytes 12-22 (CH9-16) were
zeros, consistent with the radio only sending CH1-8.

## 12. Why the parser needs two frames to lock
The zero padding in real frames can fake a frame. If the stream starts mid-frame, a stray `0x0F`
followed by 23 bytes and a `0x00` can look valid. So the parser only trusts a candidate once the
*next* 25 bytes also form a frame. Cost: about 2 frames (~36 ms) at startup.

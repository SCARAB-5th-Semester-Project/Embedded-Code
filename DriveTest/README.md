# DriveTest

A stand-in "drive" for testing the Brain's messages while CAN is not ready. Flash it on a second ESP32 (S3 or classic).

```
pio run -e esp32-s3-devkitm-1 -t upload      # or: -e esp32dev for a WROOM-32
pio device monitor
```
It prints its MAC at boot and every 5 s (the Brain's `kDriveMac` in `Brain/src/main.cpp` is this board's MAC).

What it does with each frame, like a real drive will: `CommandWatch` ignores corrupt, repeated and old commands, counts
missed ones, and says **STOP** when there is no valid command for 100 ms, or the brain says "not armed". It answers every
accepted command with a `0x180` frame (an echo, as if the motors followed perfectly), so the Brain shows the round trip.

Reading the status line: `forward` / `turn` are the two tracks un-mixed so they read like the sticks (per mille, 1000 = full;
turn + = left), `[left track | right track]` are the values actually received, then command counter, age, rate and counts.
A few `missed` right after start is normal radio loss; watch whether it keeps growing.

Uses ESP-NOW channel 1. `../DriveLink/` is the shared message code.

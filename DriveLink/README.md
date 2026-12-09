# DriveLink

The messages between the Brain and a Drive, shaped like classic CAN frames, so the same bytes go over CAN later.

| Part | What it does |
|---|---|
| `LinkFrame` | frame struct, `0x100` command (left, right, armed, counter) and `0x180` drive state, ESP-NOW wire format with CRC-8 |
| `Mixer` | `(v, w)` -> left/right track values (arcade mixing, scaled instead of clipped), invert flags |
| `CommandWatch` | the Drive's rule: no valid command for 100 ms -> stop; ignores corrupt, repeated and old frames |
| `Transport` | the interface the rest of the code uses; `EspNowTransport` is the testing one, CAN comes later |

Units: `v`, `w` and the track values are -1..+1; on the wire left/right are -1000..+1000 (percent x 10).
`w` is positive for a LEFT turn (design notes). The Brain sends a command every 20 ms even when nothing changes.

Host tests (no board needed):

    g++ -std=c++17 -Wall -Isrc tests/test_drivelink.cpp src/LinkFrame.cpp src/Mixer.cpp src/CommandWatch.cpp -o test_drivelink && ./test_drivelink

The `DriveTest/` project at the repo root runs the Drive side on a second ESP for testing.

## Decisions and open points
- IDs and the 0x100 layout come from `SCARAB_Design_Notes.md` section 4 (a proposal, not final: compare with `CAN_Bus_Data_Budget.docx`).
  There is no real Drive-side comms code yet (`Drive/include/CommsController.hpp` is empty).
- ESP-NOW is broadcast or one MAC, channel 1, no ACK needed: the next 50 Hz packet beats a retry. Vehicle-to-vehicle
  (timestamps, execute-at time, clock offset, ramp-down on silence) is a separate later layer.
- The `0x180` reply is a stand-in. The Drive's real status is `DriveStatus` in `Drive/include/ControlState.hpp`
  (health NORMAL/LIMITED/ERROR/CRITICAL, speed `limit`, `DriveFault` bit mask). Widen the reply to carry it, plus the sensor
  frames from the CAN data budget (gyro, battery, motor temperature, encoder).
- Speeds are -1..+1 (wire: per mille), not m/s yet. Track slip (chi factor / gyro PI loop) comes with the Drive's gyro.

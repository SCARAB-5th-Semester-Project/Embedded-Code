#pragma once

// Pin / wiring check for the prototype: for every wired part, is something actually there?
// Only built in the "selftest" PlatformIO environment (see platformio.ini), so the normal firmware
// is unchanged. Results are printed on the serial monitor.
//
//   pio run -e selftest -t upload
//   pio device monitor

namespace brain::selftest {

// Runs the checks, prints one [ OK ] / [FAIL] line per part and a summary, waits a few seconds,
// and does it again forever. Wiggle a wire or plug a part in and watch the line change.
[[noreturn]] void run();

} // namespace brain::selftest

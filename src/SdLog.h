#pragma once

#include <Arduino.h>
#include <SD.h>

// Writes everything that is printed through Monitor to the SD card, one new file per boot:
// /log_0001.txt, /log_0002.txt, ... Starts with the very first message after power-on.
//
// Runs in its own low-priority task, so a slow card never holds up loop() or the motor. At most the
// last second is lost when the power is cut. Without a card it keeps trying every 5 s.
class SdLog {
public:
    void begin();
    // One line: is it writing, how much, and does reading it back give the same. Call once a second.
    void report(Print& out);
    void finish(); // before a reboot: write what is left (waits up to 0.5 s)

private:
    static void taskEntry(void* parameter);
    void run();
    bool open();
    void closeFailed();
    bool writePending();
    bool verify();
    const char* diagnose(); // why there is no card, by talking to it directly

    File file_;
    bool open_ = false;
    bool reportedMissing_ = false;
    char path_[20] = "";
    uint8_t tail_[32];       // the last bytes written, to compare with the card
    size_t tailLength_ = 0;
    uint32_t lastVerifyMs_ = 0;

    // Written by the task, read by report()
    volatile uint32_t bytes_ = 0;
    volatile uint32_t cardMb_ = 0;
    volatile int verified_ = 0; // 0 = not checked yet, 1 = same, -1 = different
    const char* volatile problem_ = "starting";
    uint32_t position_ = 0; // how far Monitor's text has been written
    uint32_t lastFlushMs_ = 0;
    bool dirty_ = false;
    uint8_t buffer_[512];

    volatile bool finishing_ = false;
    volatile bool finished_ = false;
    bool taskRunning_ = false;
};

extern SdLog sdLog;

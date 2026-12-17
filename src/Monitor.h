#pragma once

#include <Arduino.h>
#include <NetworkClient.h>
#include <NetworkServer.h>

// Serial, plus the same text over WiFi, so the PlatformIO monitor works without a cable:
//   monitor_port = socket://esp32s3-dev.local:23
//
// Use Monitor.print / println / printf instead of Serial. Safe from any task (not from an interrupt).
// Printing never waits for the network: a slow or lost connection only loses text.
// Output only, whatever the PC sends is ignored. No password: anyone on the same WiFi can read it.
//
// Every line gets the time since boot in front ("[   12.345] "), except on Serial.
// SdLog writes all of it to the SD card.
//
// The first messages after boot are kept and sent to every PC that connects, because WiFi is not up
// yet when they are printed. Text printed through Monitor.live is not kept: use it for lines that
// repeat, so they don't push the useful messages out.
class MonitorPort : public Print {
public:
    static constexpr uint16_t PORT = 23;

    void begin(unsigned long baud);
    // For SdLog: copies text from `position` on and moves it forward. `skipped` = bytes that were
    // overwritten before they could be read.
    size_t read(uint32_t& position, uint8_t* out, size_t size, uint32_t& skipped);
    bool overwritten(uint32_t position);
    size_t readStartup(size_t offset, uint8_t* out, size_t size);

    void close(); // say goodbye before a reboot, so the PC notices and reconnects

    size_t write(uint8_t byte) override { return write(&byte, 1); }
    size_t write(const uint8_t* data, size_t length) override { return store(data, length, true); }
    using Print::write;

    class Live : public Print {
    public:
        explicit Live(MonitorPort& port) : port_(port) {}
        size_t write(uint8_t byte) override { return write(&byte, 1); }
        size_t write(const uint8_t* data, size_t length) override { return port_.store(data, length, false); }
        using Print::write;

    private:
        MonitorPort& port_;
    } live{*this};

private:
    static constexpr size_t RECENT_BYTES = 16384;
    static constexpr size_t STARTUP_BYTES = 8192;

    size_t store(const uint8_t* data, size_t length, bool keep);
    void put(uint8_t byte, bool keep); // with lock_ held
    static void taskEntry(void* parameter);
    void serve();
    void greet();
    bool sendRecent();
    bool send(const void* data, size_t length);

    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED; // guards the two buffers and their counters
    uint8_t recent_[RECENT_BYTES];   // ring: byte number n is at n % RECENT_BYTES
    uint32_t written_ = 0;           // bytes ever put in recent_
    char startup_[STARTUP_BYTES];
    size_t startupLength_ = 0;
    bool lineStart_ = true;          // the next character begins a new line

    // Only touched by the network task
    NetworkServer server_{PORT, 2};
    NetworkClient client_;
    bool listening_ = false;
    uint32_t sent_ = 0;              // how far the client has read recent_
    uint8_t chunk_[512];

    volatile bool closing_ = false;
    volatile bool closed_ = false;
    bool taskRunning_ = false;
};

extern MonitorPort Monitor;

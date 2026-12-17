#include "Monitor.h"

#include <WiFi.h>

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "tempConfig.hpp"

MonitorPort Monitor;

void MonitorPort::begin(unsigned long baud) {
    Serial.setTxBufferSize(1024); // so a long line doesn't hold up loop()
    Serial.begin(baud);

    if (!tempConfig::WIFI_ENABLED) {
        return;
    }

    // Core 0 with the WiFi, lowest priority: it may wait for the network, nothing waits for it
    taskRunning_ = xTaskCreatePinnedToCore(taskEntry, "monitor", 4096, this, 1, nullptr, 0) == pdPASS;
    if (!taskRunning_) {
        println("Failed to create monitor task; WiFi monitor unavailable");
    }
}

void MonitorPort::close() {
    if (!taskRunning_) {
        return;
    }
    closing_ = true;
    for (int i = 0; i < 20 && !closed_; ++i) {
        delay(10);
    }
}

size_t MonitorPort::store(const uint8_t* data, size_t length, bool keep) {
    if (data == nullptr || length == 0) {
        return 0;
    }

    char stamp[20];
    const uint32_t now = millis();
    const int stampLength = std::snprintf(stamp, sizeof(stamp), "[%5lu.%03lu] ",
                                          static_cast<unsigned long>(now / 1000),
                                          static_cast<unsigned long>(now % 1000));

    // Small pieces, so interrupts are never off for long
    for (size_t done = 0; done < length;) {
        const size_t count = std::min<size_t>(length - done, 64);
        portENTER_CRITICAL(&lock_);
        for (size_t i = 0; i < count; ++i) {
            const uint8_t byte = data[done + i];
            if (lineStart_ && byte != '\r' && byte != '\n') {
                for (int k = 0; k < stampLength; ++k) {
                    put(static_cast<uint8_t>(stamp[k]), keep);
                }
                lineStart_ = false;
            }
            put(byte, keep);
            if (byte == '\n') {
                lineStart_ = true;
            }
        }
        portEXIT_CRITICAL(&lock_);
        done += count;
    }

    Serial.write(data, length);
    return length;
}

void MonitorPort::put(uint8_t byte, bool keep) {
    recent_[written_++ % RECENT_BYTES] = byte;
    if (keep && startupLength_ < STARTUP_BYTES) {
        startup_[startupLength_++] = static_cast<char>(byte);
    }
}

size_t MonitorPort::read(uint32_t& position, uint8_t* out, size_t size, uint32_t& skipped) {
    skipped = 0;
    size_t done = 0;
    while (done < size) {
        portENTER_CRITICAL(&lock_);
        if (written_ - position > RECENT_BYTES) {
            if (done > 0) { // report the gap with the next read, where it belongs
                portEXIT_CRITICAL(&lock_);
                break;
            }
            skipped = written_ - position - RECENT_BYTES;
            position += skipped;
        }
        const size_t count = std::min<size_t>({written_ - position, size - done, 128});
        for (size_t i = 0; i < count; ++i) {
            out[done + i] = recent_[(position + i) % RECENT_BYTES];
        }
        portEXIT_CRITICAL(&lock_);
        if (count == 0) {
            break;
        }
        position += count;
        done += count;
    }
    return done;
}

bool MonitorPort::overwritten(uint32_t position) {
    portENTER_CRITICAL(&lock_);
    const bool result = written_ - position > RECENT_BYTES;
    portEXIT_CRITICAL(&lock_);
    return result;
}

size_t MonitorPort::readStartup(size_t offset, uint8_t* out, size_t size) {
    portENTER_CRITICAL(&lock_);
    const size_t length = startupLength_;
    portEXIT_CRITICAL(&lock_);
    if (offset >= length) {
        return 0;
    }
    // startup_ only ever grows, so the first `length` bytes no longer change
    const size_t count = std::min(size, length - offset);
    std::memcpy(out, startup_ + offset, count);
    return count;
}

void MonitorPort::taskEntry(void* parameter) {
    for (;;) {
        static_cast<MonitorPort*>(parameter)->serve();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void MonitorPort::serve() {
    if (closing_) {
        if (!closed_) {
            sendRecent();
            client_.stop();
            closed_ = true;
        }
        return;
    }

    if (!listening_) {
        if (WiFi.status() != WL_CONNECTED) {
            return;
        }
        server_.begin();
        server_.setNoDelay(true);
        listening_ = true;
    }

    // The newest connection wins: the old one may be a PC that went away without saying so
    if (server_.hasClient()) {
        client_.stop();
        client_ = server_.accept();
        greet();
    }

    if (client_.connected()) {
        while (client_.available() > 0 && client_.read(chunk_, sizeof(chunk_)) > 0) {
            // output only
        }
        sendRecent();
    }
}

void MonitorPort::greet() {
    portENTER_CRITICAL(&lock_);
    const size_t length = startupLength_;
    sent_ = written_;
    portEXIT_CRITICAL(&lock_);

    static constexpr char FIRST[] = "\r\n--- first messages since boot ---\r\n";
    static constexpr char LIVE[] = "\r\n--- live ---\r\n";
    // startup_ only ever grows, so the first `length` bytes no longer change
    if (send(FIRST, sizeof(FIRST) - 1) && send(startup_, length)) {
        send(LIVE, sizeof(LIVE) - 1);
    }
}

bool MonitorPort::sendRecent() {
    for (;;) {
        uint32_t skipped = 0;
        portENTER_CRITICAL(&lock_);
        if (written_ - sent_ > RECENT_BYTES) { // too slow: the oldest text is already overwritten
            skipped = written_ - sent_ - RECENT_BYTES;
            sent_ += skipped;
        }
        const size_t count = std::min<size_t>(written_ - sent_, 128);
        for (size_t i = 0; i < count; ++i) {
            chunk_[i] = recent_[(sent_ + i) % RECENT_BYTES];
        }
        portEXIT_CRITICAL(&lock_);

        if (skipped > 0) {
            char note[48];
            const int length = snprintf(note, sizeof(note), "\r\n--- %u bytes skipped ---\r\n",
                                        static_cast<unsigned int>(skipped));
            if (!send(note, length)) {
                return false;
            }
        }
        if (count == 0) {
            return true;
        }
        sent_ += count;
        if (!send(chunk_, count)) {
            return false;
        }
    }
}

bool MonitorPort::send(const void* data, size_t length) {
    if (length == 0) {
        return true;
    }
    if (client_.write(static_cast<const uint8_t*>(data), length) == length) {
        return true;
    }
    client_.stop();
    return false;
}

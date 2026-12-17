#include "SdLog.h"

#include <SPI.h>

#include <cstdio>
#include <cstring>

#include "Monitor.h"

SdLog sdLog;

namespace {
constexpr int SCK_PIN = 12;
constexpr int MISO_PIN = 13;
constexpr int MOSI_PIN = 11;
constexpr int CS_PIN = 10;
constexpr int CARD_DETECT_PIN = 14;

constexpr uint32_t FLUSH_INTERVAL_MS = 1000;
constexpr uint32_t RETRY_INTERVAL_MS = 5000;
constexpr uint32_t VERIFY_INTERVAL_MS = 5000;
} // namespace

void SdLog::begin() {
    taskRunning_ = xTaskCreatePinnedToCore(taskEntry, "sdlog", 6144, this, 1, nullptr, 0) == pdPASS;
    if (!taskRunning_) {
        Monitor.println("SD: failed to create the log task, nothing will be logged");
    }
}

void SdLog::finish() {
    if (!taskRunning_) {
        return;
    }
    finishing_ = true;
    for (int i = 0; i < 50 && !finished_; ++i) {
        delay(10);
    }
}

void SdLog::taskEntry(void* parameter) {
    static_cast<SdLog*>(parameter)->run();
}

void SdLog::run() {
    uint32_t lastTryMs = 0;
    bool tried = false;
    for (;;) {
        if (!open_ && (!tried || millis() - lastTryMs >= RETRY_INTERVAL_MS)) {
            tried = true;
            lastTryMs = millis();
            open_ = open();
        }

        if (open_ && !writePending()) {
            closeFailed();
        }
        if (open_ && dirty_ && (finishing_ || millis() - lastFlushMs_ >= FLUSH_INTERVAL_MS)) {
            file_.flush();
            dirty_ = false;
            lastFlushMs_ = millis();
        }
        if (open_ && !finishing_ && tailLength_ > 0 && millis() - lastVerifyMs_ >= VERIFY_INTERVAL_MS) {
            lastVerifyMs_ = millis();
            if (!verify()) {
                closeFailed();
            }
        }

        if (finishing_) {
            if (open_) {
                file_.close();
            }
            finished_ = true;
            for (;;) {
                vTaskDelay(pdMS_TO_TICKS(1000)); // the reboot follows
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

bool SdLog::open() {
    SD.end(); // forget a card that was pulled out
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
    if (!SD.begin(CS_PIN)) {
        problem_ = diagnose();
        if (!reportedMissing_) {
            reportedMissing_ = true;
            Monitor.printf("SD: NOT WORKING: %s. Trying again every 5 s\n", problem_);
        }
        return false;
    }

    unsigned int number = 1;
    for (; number < 9999; ++number) {
        std::snprintf(path_, sizeof(path_), "/log_%04u.txt", number);
        if (!SD.exists(path_)) {
            break;
        }
    }

    file_ = SD.open(path_, FILE_APPEND, true);
    if (!file_) {
        problem_ = "card found, but a log file can't be created (full or write-protected?)";
        if (!reportedMissing_) {
            reportedMissing_ = true;
            Monitor.println("SD: card found, but could not create a log file (full or write-protected?)");
        }
        return false;
    }

    // Card came too late for the startup messages in the normal text: write the saved copy
    if (Monitor.overwritten(position_)) {
        for (size_t offset = 0;;) {
            const size_t count = Monitor.readStartup(offset, buffer_, sizeof(buffer_));
            if (count == 0) {
                break;
            }
            file_.write(buffer_, count);
            offset += count;
        }
    }

    cardMb_ = static_cast<uint32_t>(SD.cardSize() / (1024 * 1024));
    bytes_ = 0;
    verified_ = 0;
    tailLength_ = 0;
    lastVerifyMs_ = millis();
    reportedMissing_ = false;
    Monitor.printf("SD: logging to %s (card %lu MB)\n", path_, static_cast<unsigned long>(cardMb_));
    return true;
}

void SdLog::closeFailed() {
    file_.close();
    open_ = false;
    problem_ = "writing failed";
    Monitor.println("SD: writing failed, will try to open the card again");
}

bool SdLog::writePending() {
    for (;;) {
        const uint32_t before = position_;
        uint32_t skipped = 0;
        const size_t count = Monitor.read(position_, buffer_, sizeof(buffer_), skipped);
        if (count == 0) {
            return true;
        }
        if (skipped > 0) {
            file_.printf("\n--- %lu bytes missing ---\n", static_cast<unsigned long>(skipped));
        }
        if (file_.write(buffer_, count) != count) {
            position_ = before; // again, in the next file
            return false;
        }
        dirty_ = true;
        bytes_ = bytes_ + count;
        tailLength_ = count < sizeof(tail_) ? count : sizeof(tail_);
        std::memcpy(tail_, buffer_ + count - tailLength_, tailLength_);
    }
}

// Closes the file, reads its last bytes from the card and compares them with what was written.
// Returns false if the file could not be opened again.
bool SdLog::verify() {
    file_.close();
    dirty_ = false;

    uint8_t fromCard[sizeof(tail_)];
    bool same = false;
    File check = SD.open(path_, FILE_READ);
    if (check) {
        const size_t size = check.size();
        same = size >= tailLength_ && check.seek(size - tailLength_) &&
               check.read(fromCard, tailLength_) == tailLength_ &&
               std::memcmp(fromCard, tail_, tailLength_) == 0;
        check.close();
    }
    verified_ = same ? 1 : -1;

    file_ = SD.open(path_, FILE_APPEND);
    return static_cast<bool>(file_);
}

const char* SdLog::diagnose() {
    // The first command of every SD card, at a slow speed that even bad wiring handles.
    // A working card answers 0x01.
    static constexpr uint8_t GO_IDLE[] = {0x40, 0x00, 0x00, 0x00, 0x00, 0x95};
    SD.end();
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, HIGH);
    SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE0));
    for (int i = 0; i < 20; ++i) {
        SPI.transfer(0xFF);
    }
    digitalWrite(CS_PIN, LOW);
    for (const uint8_t byte : GO_IDLE) {
        SPI.transfer(byte);
    }
    uint8_t answer = 0xFF;
    for (int i = 0; i < 10 && answer == 0xFF; ++i) {
        answer = SPI.transfer(0xFF);
    }
    digitalWrite(CS_PIN, HIGH);
    SPI.transfer(0xFF);
    SPI.endTransaction();

    switch (answer) {
        case 0x01: return "the card answers, so the wiring is fine. Format it as FAT32";
        case 0xFF: return "no answer at all. No card, no 3.3 V at the reader, or a wrong CS / DI / SCK / DO wire";
        case 0x00: return "DO (GPIO13) is stuck low. Short, or the reader has no power";
        default:   return "the answer is garbage. Loose or too long wires, or DI and DO swapped";
    }
}

void SdLog::report(Print& out) {
    pinMode(CARD_DETECT_PIN, INPUT_PULLUP);
    const int cardDetect = digitalRead(CARD_DETECT_PIN);
    if (open_) {
        out.printf("SD OK | %s, %lu bytes written | read back: %s | CD pin %d\n", path_,
                   static_cast<unsigned long>(bytes_),
                   verified_ == 0 ? "not checked yet" : verified_ > 0 ? "same, it is really on the card" : "DIFFERENT",
                   cardDetect);
    } else {
        out.printf("SD NOT LOGGING | %s | CD pin %d\n", problem_, cardDetect);
    }
}

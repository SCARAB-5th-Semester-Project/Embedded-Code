#include "PCF8574.h"
#include "Monitor.h"

#include <Arduino.h>
#include <Wire.h>

PCF8574::PCF8574(std::uint8_t address, std::uint8_t excludedAddress)
    : address_(address),
      excludedAddress_(excludedAddress),
      consecutiveReadFailures_(0),
      lastAddressCheckMs_(0),
      lastReadFailureLogMs_(0),
      lastWriteFailureLogMs_(0) {}

bool PCF8574::begin() {
    std::uint8_t detectedAddress = 0;
    if (!findAddress(detectedAddress)) {
        return false;
    }

    address_ = detectedAddress;
    return true;
}

bool PCF8574::readPort(std::uint8_t& value) {
    const std::uint8_t bytesRead =
        Wire.requestFrom(address_, static_cast<std::uint8_t>(1),
                         static_cast<std::uint8_t>(true));

    if (bytesRead != 1 || !Wire.available()) {
        if (consecutiveReadFailures_ < 3) {
            ++consecutiveReadFailures_;
        }

        const std::uint32_t now = millis();
        if (consecutiveReadFailures_ >= 3 &&
            now - lastAddressCheckMs_ >= 250) {
            lastAddressCheckMs_ = now;
            std::uint8_t detectedAddress = 0;
            if (findAddress(detectedAddress)) {
                address_ = detectedAddress;
                consecutiveReadFailures_ = 0;
            }
        }

        if (millis() - lastReadFailureLogMs_ >= 1000) {
            Monitor.println("PCF8574 read failed");
            lastReadFailureLogMs_ = millis();
        }
        return false;
    }

    consecutiveReadFailures_ = 0;
    value = static_cast<std::uint8_t>(Wire.read());
    return true;
}

bool PCF8574::writePort(std::uint8_t value) {
    Wire.beginTransmission(address_);
    Wire.write(value);
    if (Wire.endTransmission() == 0) {
        return true;
    }

    if (millis() - lastWriteFailureLogMs_ >= 1000) {
        Monitor.println("PCF8574 write failed");
        lastWriteFailureLogMs_ = millis();
    }
    return false;
}

bool PCF8574::findAddress(std::uint8_t& address) const {
    for (std::uint8_t candidate = DEFAULT_ADDRESS;
         candidate <= 0x3F;
         ++candidate) {
        if (candidate == excludedAddress_) {
            continue;
        }

        Wire.beginTransmission(candidate);
        if (Wire.endTransmission() == 0) {
            address = candidate;
            return true;
        }
    }

    return false;
}

#pragma once

#include <cstdint>

class PCF8574 {
public:
    static constexpr std::uint8_t DEFAULT_ADDRESS = 0x38;

    PCF8574(std::uint8_t address, std::uint8_t excludedAddress);

    bool begin();
    bool readPort(std::uint8_t& value);
    bool writePort(std::uint8_t value);

private:
    bool findAddress(std::uint8_t& address) const;

    std::uint8_t address_;
    std::uint8_t excludedAddress_;
    std::uint8_t consecutiveReadFailures_;
    std::uint32_t lastAddressCheckMs_;
    std::uint32_t lastReadFailureLogMs_;
    std::uint32_t lastWriteFailureLogMs_;
};

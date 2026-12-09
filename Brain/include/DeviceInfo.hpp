#pragma once

#include <cstdint>
#include <cstdio>

#include <esp_err.h>
#include <esp_mac.h>

namespace brain {

// Prints this chip's MAC address. This is the Wi-Fi station one: the address other boards use
// to reach this one over ESP-NOW.
inline void printMac() {
    uint8_t mac[6] = {};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
        printf("MAC: could not read it\n");
        return;
    }
    printf("MAC (Wi-Fi station / ESP-NOW): %02X:%02X:%02X:%02X:%02X:%02X\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

} // namespace brain

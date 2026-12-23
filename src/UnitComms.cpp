#include "UnitComms.h"

#include "Monitor.h"
#include "UnitCrypto.hpp"
#include "UnitLink.hpp"
#include "tempConfig.hpp"

#include <WiFi.h>
#include <esp_random.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

namespace unitcomms {
namespace {

const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr size_t MAX_PEERS = 8;

struct Received {
    uint8_t mac[6];
    uint8_t length;
    uint8_t data[64]; // message plus nonce and tag
    uint32_t atMs;
};
struct Peer {
    uint8_t mac[6];
    unitlink::Status status;
    uint32_t heardMs;
};

QueueHandle_t inbox = nullptr;
unitlink::Follower follower;
Peer peers[MAX_PEERS];
size_t peerCount = 0;
bool running = false;
bool master = false;
bool left = true;
bool active = false;
float track = 0.0f;
uint16_t sequence = 0;
uint32_t lastSendMs = 0;
uint32_t sendFailures = 0;
uint32_t rejected = 0; // wrong key, changed on the way, or not encrypted
unitlink::Crypto crypto;

// Runs in the WiFi task: only copy, the rest happens in update()
void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int length) {
    Received message{};
    if (length <= 0 || static_cast<size_t>(length) > sizeof(message.data)) return;
    memcpy(message.mac, info->src_addr, 6);
    memcpy(message.data, data, length);
    message.length = static_cast<uint8_t>(length);
    message.atMs = millis();
    xQueueSend(inbox, &message, 0);
}

void send(const void* data, size_t length) {
    uint8_t nonce[unitlink::NONCE_SIZE];
    esp_fill_random(nonce, sizeof(nonce)); // true random while the radio is on
    uint8_t sealed[sizeof(Received::data)];
    const size_t size = crypto.seal(nonce, static_cast<const uint8_t*>(data), length, sealed);
    if (size == 0 || esp_now_send(BROADCAST, sealed, size) != ESP_OK) ++sendFailures;
}

void remember(const uint8_t* mac, const unitlink::Status& status, uint32_t atMs) {
    size_t i = 0;
    while (i < peerCount && memcmp(peers[i].mac, mac, 6) != 0) ++i;
    if (i == MAX_PEERS) return;
    if (i == peerCount) {
        ++peerCount;
        memcpy(peers[i].mac, mac, 6);
        Monitor.printf("LINK: unit found, %s\n", status.isLeft ? "left" : "right");
    }
    peers[i].status = status;
    peers[i].heardMs = atMs;
}

} // namespace

bool begin(bool isMaster, bool isLeft) {
    if (running) return true;
    if (!tempConfig::WIFI_ENABLED) {
        Monitor.println("LINK: off, WIFI_ENABLED is false");
        return false;
    }
    master = isMaster;
    left = isLeft;
    if (!crypto.begin(tempConfig::UNIT_KEY)) {
        Monitor.println("LINK: off, encryption key not accepted");
        return false;
    }

    // All units must be on one channel. Joined to a network, its channel is used (OTA keeps
    // working, but every unit must then be on that network). Otherwise a fixed one.
    WiFi.mode(WIFI_STA);
    if (WiFi.status() != WL_CONNECTED) {
        WiFi.setAutoReconnect(false);
        WiFi.disconnect();
        esp_wifi_set_channel(tempConfig::UNIT_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    }
    esp_wifi_set_ps(WIFI_PS_NONE); // power saving delays reception

    inbox = xQueueCreate(16, sizeof(Received));
    if (inbox == nullptr || esp_now_init() != ESP_OK ||
        esp_now_register_recv_cb(onReceive) != ESP_OK) {
        Monitor.println("LINK: ESP-NOW failed to start");
        return false;
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST, 6);
    if (esp_now_add_peer(&peer) != ESP_OK) {
        Monitor.println("LINK: broadcast peer failed");
        return false;
    }
    running = true;
    Monitor.printf("LINK: started as %s %s, group %u\n", master ? "master" : "slave",
                   left ? "left" : "right", static_cast<unsigned int>(tempConfig::UNIT_GROUP));
    return true;
}

bool started() { return running; }

void update(bool radioOk, float forward, float turn, uint8_t driveState) {
    if (!running) return;

    Received message;
    while (xQueueReceive(inbox, &message, 0) == pdTRUE) {
        unitlink::Command command;
        unitlink::Status status;
        uint8_t plain[sizeof(message.data)];
        const size_t length = crypto.open(message.data, message.length, plain, sizeof(plain));
        if (length == 0) {
            ++rejected;
            continue;
        }
        if (!master && unitlink::decode(plain, length, unitlink::Type::Command,
                                        tempConfig::UNIT_GROUP, command)) {
            follower.accept(command, message.atMs, false);
        } else if (master && unitlink::decode(plain, length, unitlink::Type::Status,
                                              tempConfig::UNIT_GROUP, status)) {
            remember(message.mac, status, message.atMs);
        }
    }

    const uint32_t now = millis();
    if (master && now - lastSendMs >= unitlink::SEND_INTERVAL_MS) {
        lastSendMs = now;
        unitlink::Command command{};
        command.magic = unitlink::MAGIC;
        command.version = unitlink::VERSION;
        command.type = unitlink::Type::Command;
        command.group = tempConfig::UNIT_GROUP;
        command.sequence = ++sequence;
        command.sentMs = now;
        command.executeAtMs = now + unitlink::INPUT_DELAY_MS;
        command.forward = radioOk ? unitlink::pack(forward) : 0;
        command.turn = radioOk ? unitlink::pack(turn) : 0;
        command.enabled = radioOk ? 1 : 0;
        send(&command, sizeof(command));
        follower.accept(command, now, true);
    } else if (!master && now - lastSendMs >= unitlink::STATUS_INTERVAL_MS) {
        lastSendMs = now;
        const unitlink::Status status{unitlink::MAGIC, unitlink::VERSION, unitlink::Type::Status,
                                      tempConfig::UNIT_GROUP, static_cast<uint8_t>(left), driveState,
                                      static_cast<uint8_t>(follower.linked(now)),
                                      follower.lastSequence(), follower.lost()};
        send(&status, sizeof(status));
    }

    const unitlink::Follower::Motion motion = follower.update(millis());
    active = motion.active;
    track = active ? unitlink::trackSpeed(motion.forward, motion.turn, left) : 0.0f;
}

bool trackCommand(float& speed) {
    speed = track;
    return running && active;
}

void report(Print& out) {
    if (!running) return;
    const uint32_t now = millis();
    if (rejected > 0) out.printf("LINK: %lu messages rejected\n", static_cast<unsigned long>(rejected));
    if (!master) {
        out.printf("LINK slave: %s, seq %u, lost %u, track %+.2f\n",
                   follower.linked(now) ? "linked" : "no master",
                   follower.lastSequence(), follower.lost(), track);
        return;
    }
    out.printf("LINK master: %u unit(s), %lu send failures, track %+.2f\n",
               static_cast<unsigned int>(peerCount), static_cast<unsigned long>(sendFailures), track);
    for (size_t i = 0; i < peerCount; ++i) {
        const Peer& peer = peers[i];
        out.printf("  %02X:%02X %s, %s, drive %u, lost %u, heard %lu ms ago\n",
                   peer.mac[4], peer.mac[5], peer.status.isLeft ? "left" : "right",
                   peer.status.linked ? "linked" : "not linked", peer.status.driveState,
                   peer.status.lost, static_cast<unsigned long>(now - peer.heardMs));
    }
}

} // namespace unitcomms

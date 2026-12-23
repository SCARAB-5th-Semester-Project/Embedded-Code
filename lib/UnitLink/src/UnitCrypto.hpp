#pragma once
// Encrypts and authenticates the messages between units (AES-128-GCM, one key shared by all units).
// Done here and not by ESP-NOW, because ESP-NOW cannot encrypt broadcasts.
// On air: nonce (12) | encrypted message | tag (16)
// Old messages that were recorded and sent again are NOT detected here.

#include <cstddef>
#include <cstdint>
#include <cstring>

#include <psa/crypto.h>

namespace unitlink {

constexpr size_t KEY_SIZE = 16;
constexpr size_t NONCE_SIZE = 12;
constexpr size_t TAG_SIZE = 16;
constexpr size_t CRYPTO_OVERHEAD = NONCE_SIZE + TAG_SIZE;

class Crypto {
public:
    Crypto() = default;
    ~Crypto() { psa_destroy_key(key_); }
    Crypto(const Crypto&) = delete;
    Crypto& operator=(const Crypto&) = delete;

    bool begin(const uint8_t (&key)[KEY_SIZE]) {
        if (psa_crypto_init() != PSA_SUCCESS) return false;
        psa_destroy_key(key_); // does nothing if there is no key yet
        psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
        psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
        psa_set_key_bits(&attributes, KEY_SIZE * 8);
        psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
        psa_set_key_algorithm(&attributes, PSA_ALG_GCM);
        return psa_import_key(&attributes, key, KEY_SIZE, &key_) == PSA_SUCCESS;
    }

    // `out` needs length + CRYPTO_OVERHEAD bytes. The nonce must never repeat for the same key.
    // Returns the number of bytes to send, 0 on failure.
    size_t seal(const uint8_t (&nonce)[NONCE_SIZE], const uint8_t* plain, size_t length, uint8_t* out) {
        std::memcpy(out, nonce, NONCE_SIZE);
        size_t written = 0; // encrypted message with the tag behind it
        const psa_status_t status = psa_aead_encrypt(
            key_, PSA_ALG_GCM, nonce, NONCE_SIZE, nullptr, 0, plain, length, out + NONCE_SIZE,
            length + TAG_SIZE, &written);
        return status == PSA_SUCCESS ? NONCE_SIZE + written : 0;
    }

    // Returns the length of the message, 0 if it is not from a holder of the key or was changed.
    size_t open(const uint8_t* data, size_t length, uint8_t* plain, size_t capacity) {
        if (length <= CRYPTO_OVERHEAD || length - CRYPTO_OVERHEAD > capacity) return 0;
        size_t written = 0;
        const psa_status_t status = psa_aead_decrypt(
            key_, PSA_ALG_GCM, data, NONCE_SIZE, nullptr, 0, data + NONCE_SIZE,
            length - NONCE_SIZE, plain, capacity, &written);
        return status == PSA_SUCCESS ? written : 0;
    }

private:
    psa_key_id_t key_ = 0; // 0: no key
};

} // namespace unitlink

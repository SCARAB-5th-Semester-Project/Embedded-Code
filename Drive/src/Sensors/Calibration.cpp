#include "Calibration.hpp"

#include <utility>

namespace drive::sensors {

std::expected<NvsBlobStore, esp_err_t> NvsBlobStore::create(const char* ns) {
    nvs_handle_t h{};
    if (esp_err_t err = nvs_open(ns, NVS_READWRITE, &h); err != ESP_OK)
        return std::unexpected(err);
    return NvsBlobStore{h};
}

NvsBlobStore& NvsBlobStore::operator=(NvsBlobStore&& o) noexcept {
    if (this != &o) {
        if (handle_) nvs_close(handle_);
        handle_ = std::exchange(o.handle_, 0);
    }
    return *this;
}

NvsBlobStore::~NvsBlobStore() {
    if (handle_) nvs_close(handle_);
}

esp_err_t NvsBlobStore::writeBlob(const char* key, std::span<const uint8_t> in) {
    if (esp_err_t err = nvs_set_blob(handle_, key, in.data(), in.size()); err != ESP_OK)
        return err;
    return nvs_commit(handle_);
}

esp_err_t NvsBlobStore::readBlob(const char* key, std::span<uint8_t> out) {
    size_t len = out.size();
    esp_err_t err = nvs_get_blob(handle_, key, out.data(), &len);
    if (err != ESP_OK) return err;
    return len == out.size() ? ESP_OK : ESP_ERR_INVALID_SIZE;
}

} // namespace drive::sensors
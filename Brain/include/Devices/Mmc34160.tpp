#include "Mmc34160.hpp"

#include <array>
#include <span>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace brain::devices {

template <drive::physical::RegisterDevice Dev>
std::expected<Mmc34160<Dev>, esp_err_t> Mmc34160<Dev>::create(Dev dev) {
    uint8_t id = 0;
    esp_err_t e = dev.readRegisters(regProductId, std::span{&id, 1});
    if (e != ESP_OK) return std::unexpected(e);
    if (id != productId) return std::unexpected(ESP_ERR_NOT_FOUND);

    const uint8_t res16bit = 0x00;
    e = dev.writeRegisters(regControl1, std::span{&res16bit, 1});
    if (e != ESP_OK) return std::unexpected(e);

    Mmc34160 mag(std::move(dev));
    e = mag.refreshOffset();
    if (e != ESP_OK) return std::unexpected(e);
    return mag;
}

template <drive::physical::RegisterDevice Dev>
esp_err_t Mmc34160<Dev>::pulse(uint8_t setOrReset) {
    esp_err_t e = dev_.writeRegisters(regControl0, std::span{&ctrlRefill, 1});
    if (e != ESP_OK) return e;
    vTaskDelay(pdMS_TO_TICKS(50));   // capacitor needs ~50 ms to charge
    e = dev_.writeRegisters(regControl0, std::span{&setOrReset, 1});
    vTaskDelay(pdMS_TO_TICKS(1));
    return e;
}

template <drive::physical::RegisterDevice Dev>
std::expected<Vector3, esp_err_t> Mmc34160<Dev>::measureRawCounts() {
    esp_err_t e = dev_.writeRegisters(regControl0, std::span{&ctrlTakeMeasurement, 1});
    if (e != ESP_OK) return std::unexpected(e);

    // 16-bit mode takes ~8 ms. Poll the "done" bit a few times rather than trusting a fixed wait.
    uint8_t status = 0;
    for (int tries = 0; tries < 5; tries++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        e = dev_.readRegisters(regStatus, std::span{&status, 1});
        if (e != ESP_OK) return std::unexpected(e);
        if (status & statusMeasDone) break;
    }
    if (!(status & statusMeasDone)) return std::unexpected(ESP_ERR_TIMEOUT);

    std::array<uint8_t, 6> raw{};
    e = dev_.readRegisters(regXoutLow, raw);
    if (e != ESP_OK) return std::unexpected(e);

    auto axis = [&](int i) { return static_cast<float>(raw[i] | (raw[i + 1] << 8)); };
    return Vector3{axis(0), axis(2), axis(4)};
}

template <drive::physical::RegisterDevice Dev>
esp_err_t Mmc34160<Dev>::refreshOffset() {
    // RESET first, SET last: the sensor is left in the SET direction, which readGauss() assumes.
    esp_err_t e = pulse(ctrlReset);
    if (e != ESP_OK) return e;
    auto afterReset = measureRawCounts();
    if (!afterReset) return afterReset.error();

    e = pulse(ctrlSet);
    if (e != ESP_OK) return e;
    auto afterSet = measureRawCounts();
    if (!afterSet) return afterSet.error();

    offsetCounts_.x = (afterSet->x + afterReset->x) / 2;
    offsetCounts_.y = (afterSet->y + afterReset->y) / 2;
    offsetCounts_.z = (afterSet->z + afterReset->z) / 2;
    return ESP_OK;
}

template <drive::physical::RegisterDevice Dev>
std::expected<Vector3, esp_err_t> Mmc34160<Dev>::readGauss() {
    auto c = measureRawCounts();
    if (!c) return std::unexpected(c.error());
    return Vector3{
        static_cast<float>(c->x - offsetCounts_.x) / kMmcCountsPerGauss,
        static_cast<float>(c->y - offsetCounts_.y) / kMmcCountsPerGauss,
        static_cast<float>(c->z - offsetCounts_.z) / kMmcCountsPerGauss,
    };
}

} // namespace brain::devices

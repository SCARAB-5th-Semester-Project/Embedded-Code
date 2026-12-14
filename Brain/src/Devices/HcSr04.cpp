#include "HcSr04.hpp"

#include <esp_attr.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace brain::devices {

namespace {
constexpr uint32_t kTriggerPulseUs = 10;
constexpr uint32_t kWaitMs         = 30;   // ~5 m round trip; a missing echo ends the wait here
}

std::expected<HcSr04, esp_err_t> HcSr04::create(gpio_num_t trig, gpio_num_t echo) {
    gpio_config_t out{};
    out.pin_bit_mask = 1ULL << trig;
    out.mode = GPIO_MODE_OUTPUT;
    esp_err_t e = gpio_config(&out);
    if (e != ESP_OK) return std::unexpected(e);
    gpio_set_level(trig, 0);

    gpio_config_t in{};
    in.pin_bit_mask = 1ULL << echo;
    in.mode = GPIO_MODE_INPUT;
    in.intr_type = GPIO_INTR_ANYEDGE;
    e = gpio_config(&in);
    if (e != ESP_OK) return std::unexpected(e);

    // One shared interrupt service for all GPIOs. Already installed (2nd sensor) is fine.
    e = gpio_install_isr_service(0);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return std::unexpected(e);

    auto timing = std::make_unique<EchoTiming>();
    timing->echo = echo;
    e = gpio_isr_handler_add(echo, &HcSr04::onEchoEdge, timing.get());
    if (e != ESP_OK) return std::unexpected(e);

    return HcSr04(trig, std::move(timing));
}

HcSr04::~HcSr04() {
    if (timing_) gpio_isr_handler_remove(timing_->echo);
}

void IRAM_ATTR HcSr04::onEchoEdge(void* arg) {
    auto* t = static_cast<EchoTiming*>(arg);
    const int64_t now = esp_timer_get_time();
    if (gpio_get_level(t->echo)) {
        t->riseUs = now;                       // echo started
    } else if (t->riseUs != 0) {
        t->widthUs = now - t->riseUs;          // echo ended: this is the round-trip time
    }
}

std::expected<float, esp_err_t> HcSr04::readCm() {
    timing_->riseUs = 0;
    timing_->widthUs = 0;

    gpio_set_level(trig_, 1);
    esp_rom_delay_us(kTriggerPulseUs);
    gpio_set_level(trig_, 0);

    vTaskDelay(pdMS_TO_TICKS(kWaitMs));

    const int64_t width = timing_->widthUs;
    if (width <= 0) return std::unexpected(ESP_ERR_TIMEOUT);
    return cmFromEchoUs(static_cast<uint32_t>(width));
}

} // namespace brain::devices

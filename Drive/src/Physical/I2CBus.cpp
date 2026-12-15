#include "I2CBus.hpp"

namespace drive::physical {

// care, a static function
std::expected<I2CBus, esp_err_t> 
I2CBus::create(gpio_num_t sda, gpio_num_t scl, i2c_port_num_t port) {
    i2c_master_bus_config_t cfg{};
    cfg.i2c_port = port;
    cfg.sda_io_num = sda;
    cfg.scl_io_num = scl;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t handle{};
    esp_err_t err = i2c_new_master_bus(&cfg, &handle);
    if ( err != ESP_OK) {
        return std::unexpected(err);
    }
    return I2CBus(handle);
}



I2CBus::~I2CBus() {
    if (bus_) {
        i2c_del_master_bus(bus_);
    }
}


std::expected<I2CDevice, esp_err_t>
I2CBus::addDevice(uint8_t address, uint32_t sclSpeedHz) {
    i2c_device_config_t cfg{};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address  = address;
    cfg.scl_speed_hz    = sclSpeedHz;

    i2c_master_dev_handle_t handle{};
    esp_err_t err = i2c_master_bus_add_device(bus_, &cfg, &handle);
    if ( err != ESP_OK) {
        return std::unexpected(err);
    }
    return I2CDevice(handle);
}

} // namespace drive::physical
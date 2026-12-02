#include "board_i2c.h"
#include "board_pins.h"
#include "esp_log.h"

static const char *TAG = "board_i2c";

esp_err_t board_i2c_bus_init(const board_i2c_bus_config_t *cfg, i2c_master_bus_handle_t *out_bus)
{
    if (cfg == NULL || out_bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = cfg->port,
        .sda_io_num = cfg->sda_pin,
        .scl_io_num = cfg->scl_pin,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = cfg->intr_priority,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = cfg->enable_internal_pullup,
            .allow_pd = false,
        },
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, out_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init I2C bus on SDA=%d SCL=%d: %s",
                 (int)cfg->sda_pin, (int)cfg->scl_pin, esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "I2C bus ready (port=%d, SDA=%d, SCL=%d, pullup=%d)",
             (int)cfg->port, (int)cfg->sda_pin, (int)cfg->scl_pin, (int)cfg->enable_internal_pullup);
    return ESP_OK;
}

esp_err_t board_i2c_bus_deinit(i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return i2c_del_master_bus(bus);
}

esp_err_t board_i2c_add_device(i2c_master_bus_handle_t bus,
                               uint8_t addr_7bit,
                               uint32_t scl_speed_hz,
                               i2c_master_dev_handle_t *out_dev)
{
    if (bus == NULL || out_dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr_7bit,
        .scl_speed_hz = scl_speed_hz,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = false,
        },
    };

    return i2c_master_bus_add_device(bus, &dev_cfg, out_dev);
}

esp_err_t board_i2c_probe_addr(i2c_master_bus_handle_t bus, uint8_t addr_7bit, int timeout_ms)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return i2c_master_probe(bus, addr_7bit, timeout_ms);
}

void board_i2c_scan(i2c_master_bus_handle_t bus, int timeout_ms)
{
    if (bus == NULL) {
        ESP_LOGW(TAG, "Cannot scan NULL I2C bus");
        return;
    }

    ESP_LOGI(TAG, "Scanning I2C bus...");
    int found = 0;
    for (uint8_t addr = 0x08u; addr <= 0x77u; addr++) {
        if (i2c_master_probe(bus, addr, timeout_ms) == ESP_OK) {
            ESP_LOGI(TAG, "  Found device at 0x%02X", addr);
            found++;
        }
    }
    ESP_LOGI(TAG, "I2C scan complete: %d device(s) found", found);
}
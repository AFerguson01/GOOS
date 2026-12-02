#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_port_t port;              /* e.g., I2C_NUM_0 */
    gpio_num_t sda_pin;           /* BOARD_PIN_I2C_SDA (GPIO8) */
    gpio_num_t scl_pin;           /* BOARD_PIN_I2C_SCL (GPIO9) */
    uint32_t clk_speed_hz;        /* e.g., 100000 for bring-up, 400000 for fast mode */
    bool enable_internal_pullup;  /* Set false if external 4.7k pull-ups are fitted */
    int intr_priority;            /* 0 for default */
} board_i2c_bus_config_t;

esp_err_t board_i2c_bus_init(const board_i2c_bus_config_t *cfg, i2c_master_bus_handle_t *out_bus);
esp_err_t board_i2c_bus_deinit(i2c_master_bus_handle_t bus);

esp_err_t board_i2c_add_device(i2c_master_bus_handle_t bus,
                               uint8_t addr_7bit,
                               uint32_t scl_speed_hz,
                               i2c_master_dev_handle_t *out_dev);

esp_err_t board_i2c_probe_addr(i2c_master_bus_handle_t bus, uint8_t addr_7bit, int timeout_ms);
void board_i2c_scan(i2c_master_bus_handle_t bus, int timeout_ms);

#ifdef __cplusplus
}
#endif
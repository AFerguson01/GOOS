#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t addr_7bit;
} board_mcp23017_t;

esp_err_t board_mcp23017_init(board_mcp23017_t *chip,
                               i2c_master_bus_handle_t bus,
                               uint8_t addr_7bit,
                               uint32_t scl_speed_hz);

esp_err_t board_mcp23017_set_pin_dir(board_mcp23017_t *chip, uint8_t pin, bool is_input);
esp_err_t board_mcp23017_set_pin_pullup(board_mcp23017_t *chip, uint8_t pin, bool enable_pullup);
esp_err_t board_mcp23017_write_pin(board_mcp23017_t *chip, uint8_t pin, bool high);
esp_err_t board_mcp23017_read_pin(board_mcp23017_t *chip, uint8_t pin, bool *out_high);

esp_err_t board_mcp23017_write_port(board_mcp23017_t *chip, uint8_t port, uint8_t value);
esp_err_t board_mcp23017_read_port(board_mcp23017_t *chip, uint8_t port, uint8_t *out_value);

esp_err_t board_mcp23017_config_irq(board_mcp23017_t *chip, bool mirror, bool open_drain, bool active_high);
esp_err_t board_mcp23017_set_pin_irq(board_mcp23017_t *chip, uint8_t pin, bool enable);
esp_err_t board_mcp23017_set_pin_irq_mode(board_mcp23017_t *chip, uint8_t pin, bool compare_to_defval, bool defval_high);
esp_err_t board_mcp23017_read_int_flags(board_mcp23017_t *chip, uint8_t port, uint8_t *out_flags);
esp_err_t board_mcp23017_read_int_cap(board_mcp23017_t *chip, uint8_t port, uint8_t *out_cap);

#ifdef __cplusplus
}
#endif
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Run the shared I2C bus and I2C peripheral bring-up suite.
 *
 * Verifies the shared I2C bus (SDA/SCL), scans expected device addresses,
 * and runs pass/fail checks for ADS1115, DAC3100, and MCP23017 expanders.
 *
 * Returns: ESP_OK if all checks pass, or ESP_FAIL / error code on failure.
 */
esp_err_t bringup_i2c_run(void);

#ifdef __cplusplus
}
#endif
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Run hardware bring-up tests for the ADS1115 ADC.
 *
 * Initializes the shared I2C bus via board_i2c, verifies ADS1115 reads,
 * logs pass/fail results, and tears down the I2C bus before returning.
 *
 * Returns: ESP_OK if all checks pass, or ESP_FAIL / error code on failure.
 */
esp_err_t bringup_ads1115_run(void);

#ifdef __cplusplus
}
#endif
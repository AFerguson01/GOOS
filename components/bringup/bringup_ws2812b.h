#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Run hardware bring-up tests for the WS2812B 12-LED piano-note strip.
 *
 * Initializes the RMT TX strip on GPIO 43, clears the LEDs, steps through
 * the 12 C-B note positions, tests color fills and an alternating pattern,
 * logs pass/fail results, and tears down strip resources before returning.
 *
 * Returns: ESP_OK if all checks pass, or ESP_FAIL / error code on failure.
 */
esp_err_t bringup_ws2812b_run(void);

#ifdef __cplusplus
}
#endif
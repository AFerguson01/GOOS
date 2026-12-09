#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} board_ws2812b_rgb_t;

typedef struct {
    gpio_num_t data_gpio;       /* Default: BOARD_PIN_WS2812B_DATA (GPIO 43) */
    uint16_t led_count;         /* Default: BOARD_WS2812B_LED_COUNT (12) */
    uint32_t resolution_hz;     /* Default: 10 MHz (100 ns tick) */
} board_ws2812b_cfg_t;

typedef struct {
    rmt_channel_handle_t tx_chan;
    rmt_encoder_handle_t bytes_encoder;
    rmt_encoder_handle_t copy_encoder;
    gpio_num_t data_gpio;
    uint16_t led_count;
    uint8_t *grb_buf;           /* Wire order for WS2812B: G, R, B per LED */
} board_ws2812b_t;

esp_err_t board_ws2812b_init(board_ws2812b_t *strip, const board_ws2812b_cfg_t *cfg);
esp_err_t board_ws2812b_deinit(board_ws2812b_t *strip);

esp_err_t board_ws2812b_set_pixel_rgb_to_buf(board_ws2812b_t *strip, uint16_t index, uint8_t r, uint8_t g, uint8_t b);
esp_err_t board_ws2812b_fill_rgb_to_buf(board_ws2812b_t *strip, uint8_t r, uint8_t g, uint8_t b);
esp_err_t board_ws2812b_clear_to_buf(board_ws2812b_t *strip);
esp_err_t board_ws2812b_refresh(board_ws2812b_t *strip);

#ifdef __cplusplus
}
#endif
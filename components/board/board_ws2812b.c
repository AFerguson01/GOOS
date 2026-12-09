#include "board_ws2812b.h"

#include <stdlib.h>
#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "board_ws2812b";

#define WS2812B_DEFAULT_RES_HZ      (10 * 1000 * 1000) /* 10 MHz -> 100 ns per tick */
#define WS2812B_RESET_DELAY_US      80u                /* > 50 us reset/latch time */

/* WS2812B timing in 100 ns ticks (scaled proportionally if resolution_hz differs) */
#define WS2812B_T0H_NS              350u
#define WS2812B_T0L_NS              800u
#define WS2812B_T1H_NS              700u
#define WS2812B_T1L_NS              600u

static uint32_t ns_to_ticks(uint32_t resolution_hz, uint32_t ns)
{
    uint64_t ticks = ((uint64_t)resolution_hz * (uint64_t)ns + 500000000ULL) / 1000000000ULL;
    return (ticks == 0ULL) ? 1u : (uint32_t)ticks;
}

static esp_err_t ws2812b_init_encoders(board_ws2812b_t *strip, uint32_t resolution_hz)
{
    uint32_t t0h = ns_to_ticks(resolution_hz, WS2812B_T0H_NS);
    uint32_t t0l = ns_to_ticks(resolution_hz, WS2812B_T0L_NS);
    uint32_t t1h = ns_to_ticks(resolution_hz, WS2812B_T1H_NS);
    uint32_t t1l = ns_to_ticks(resolution_hz, WS2812B_T1L_NS);

    rmt_bytes_encoder_config_t bytes_cfg = {
        .bit0 = {
            .level0 = 1,
            .duration0 = (uint16_t)t0h,
            .level1 = 0,
            .duration1 = (uint16_t)t0l,
        },
        .bit1 = {
            .level0 = 1,
            .duration0 = (uint16_t)t1h,
            .level1 = 0,
            .duration1 = (uint16_t)t1l,
        },
        .flags = {
            .msb_first = 1,
        },
    };
    ESP_RETURN_ON_ERROR(rmt_new_bytes_encoder(&bytes_cfg, &strip->bytes_encoder),
                        TAG, "bytes encoder create failed");

    rmt_copy_encoder_config_t copy_cfg = {};
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(&copy_cfg, &strip->copy_encoder),
                        TAG, "copy encoder create failed");

    return ESP_OK;
}

esp_err_t board_ws2812b_init(board_ws2812b_t *strip, const board_ws2812b_cfg_t *cfg)
{
    if (strip == NULL || cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t count = (cfg->led_count > 0u) ? cfg->led_count : 12u;
    uint32_t res_hz = (cfg->resolution_hz > 0u) ? cfg->resolution_hz : WS2812B_DEFAULT_RES_HZ;

    memset(strip, 0, sizeof(*strip));
    strip->data_gpio = cfg->data_gpio;
    strip->led_count = count;

    size_t buf_len = (size_t)count * 3u;
    strip->grb_buf = calloc(1, buf_len);
    if (strip->grb_buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = cfg->data_gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = res_hz,
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
        .flags = {
            .invert_out = false,
            .with_dma = false,
        },
    };

    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &strip->tx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT TX channel create failed: %s", esp_err_to_name(err));
        board_ws2812b_deinit(strip);
        return err;
    }

    err = ws2812b_init_encoders(strip, res_hz);
    if (err != ESP_OK) {
        board_ws2812b_deinit(strip);
        return err;
    }

    err = rmt_enable(strip->tx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT channel enable failed: %s", esp_err_to_name(err));
        board_ws2812b_deinit(strip);
        return err;
    }

    ESP_LOGI(TAG, "WS2812B ready on GPIO %d (%u LEDs @ %lu Hz)",
             (int)strip->data_gpio, strip->led_count, (unsigned long)res_hz);
    return ESP_OK;
}

esp_err_t board_ws2812b_deinit(board_ws2812b_t *strip)
{
    if (strip == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (strip->tx_chan != NULL) {
        rmt_disable(strip->tx_chan);
        rmt_del_channel(strip->tx_chan);
        strip->tx_chan = NULL;
    }

    if (strip->bytes_encoder != NULL) {
        rmt_del_encoder(strip->bytes_encoder);
        strip->bytes_encoder = NULL;
    }

    if (strip->copy_encoder != NULL) {
        rmt_del_encoder(strip->copy_encoder);
        strip->copy_encoder = NULL;
    }

    free(strip->grb_buf);
    strip->grb_buf = NULL;
    strip->led_count = 0u;

    return ESP_OK;
}

esp_err_t board_ws2812b_set_pixel_rgb_to_buf(board_ws2812b_t *strip, uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (strip == NULL || strip->grb_buf == NULL || index >= strip->led_count) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t offset = (size_t)index * 3u;
    strip->grb_buf[offset + 0u] = g;
    strip->grb_buf[offset + 1u] = r;
    strip->grb_buf[offset + 2u] = b;
    return ESP_OK;
}

esp_err_t board_ws2812b_fill_rgb_to_buf(board_ws2812b_t *strip, uint8_t r, uint8_t g, uint8_t b)
{
    if (strip == NULL || strip->grb_buf == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    for (uint16_t i = 0; i < strip->led_count; i++) {
        size_t offset = (size_t)i * 3u;
        strip->grb_buf[offset + 0u] = g;
        strip->grb_buf[offset + 1u] = r;
        strip->grb_buf[offset + 2u] = b;
    }
    return ESP_OK;
}

esp_err_t board_ws2812b_clear_to_buf(board_ws2812b_t *strip)
{
    return board_ws2812b_fill_rgb_to_buf(strip, 0u, 0u, 0u);
}

esp_err_t board_ws2812b_refresh(board_ws2812b_t *strip)
{
    if (strip == NULL || strip->tx_chan == NULL || strip->bytes_encoder == NULL || strip->grb_buf == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags = {
            .eot_level = 0,
        },
    };

    size_t buf_len = (size_t)strip->led_count * 3u;
    esp_err_t err = rmt_transmit(strip->tx_chan, strip->bytes_encoder, strip->grb_buf, buf_len, &tx_cfg);
    if (err != ESP_OK) {
        return err;
    }

    err = rmt_tx_wait_all_done(strip->tx_chan, portMAX_DELAY);
    if (err != ESP_OK) {
        return err;
    }

    esp_rom_delay_us(WS2812B_RESET_DELAY_US);
    return ESP_OK;
}
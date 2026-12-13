#include "bringup_ws2812b.h"

#include <stdint.h>
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_pins.h"
#include "board_ws2812b.h"

static const char *TAG = "bringup_ws2812b";

#define WS2812B_BRINGUP_RMT_RES_HZ   10000000u
#define WS2812B_STEP_DELAY_MS        150u
#define WS2812B_PATTERN_HOLD_MS      400u
#define WS2812B_DIM_LEVEL            24u

typedef struct {
    int passed;
    int failed;
} bringup_stats_t;

static const char *const k_note_names[BOARD_WS2812B_LED_COUNT] = {
    "C", "C#", "D", "Eb", "E", "F", "F#", "G", "Ab", "A", "Bb", "B"
};

static void record_check(bringup_stats_t *stats, const char *name, esp_err_t err)
{
    if (err == ESP_OK) {
        stats->passed++;
        ESP_LOGI(TAG, "[PASS] %s", name);
    } else {
        stats->failed++;
        ESP_LOGE(TAG, "[FAIL] %s (%s)", name, esp_err_to_name(err));
    }
}

static esp_err_t check_ws2812b_init_and_clear(board_ws2812b_t *strip)
{
    board_ws2812b_cfg_t cfg = {
        .data_gpio = (gpio_num_t)BOARD_PIN_WS2812B_DATA,
        .led_count = BOARD_WS2812B_LED_COUNT,
        .resolution_hz = WS2812B_BRINGUP_RMT_RES_HZ,
    };

    esp_err_t err = board_ws2812b_init(strip, &cfg);
    if (err != ESP_OK) {
        return err;
    }

    err = board_ws2812b_clear_to_buf(strip);
    if (err != ESP_OK) {
        return err;
    }

    err = board_ws2812b_refresh(strip);
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "  WS2812B strip initialized on GPIO %d (%u LEDs) and cleared",
             (int)BOARD_PIN_WS2812B_DATA, (unsigned)BOARD_WS2812B_LED_COUNT);
    return ESP_OK;
}

static esp_err_t check_ws2812b_note_walk(board_ws2812b_t *strip)
{
    ESP_LOGI(TAG, "  Stepping through C-B piano LEDs (0..%u)...",
             (unsigned)(BOARD_WS2812B_LED_COUNT - 1u));

    for (uint16_t i = 0; i < BOARD_WS2812B_LED_COUNT; i++) {
        esp_err_t err = board_ws2812b_clear_to_buf(strip);
        if (err != ESP_OK) {
            return err;
        }

        err = board_ws2812b_set_pixel_rgb_to_buf(strip, i, 0u, WS2812B_DIM_LEVEL, 0u);
        if (err != ESP_OK) {
            return err;
        }

        err = board_ws2812b_refresh(strip);
        if (err != ESP_OK) {
            return err;
        }

        ESP_LOGI(TAG, "  Note LED [%u] (%s) active", (unsigned)i, k_note_names[i]);
        vTaskDelay(pdMS_TO_TICKS(WS2812B_STEP_DELAY_MS));
    }

    esp_err_t err = board_ws2812b_clear_to_buf(strip);
    if (err != ESP_OK) {
        return err;
    }

    return board_ws2812b_refresh(strip);
}

static esp_err_t check_ws2812b_pattern(board_ws2812b_t *strip)
{
    const board_ws2812b_rgb_t fills[] = {
        { .r = WS2812B_DIM_LEVEL, .g = 0u,                .b = 0u },
        { .r = 0u,                .g = WS2812B_DIM_LEVEL, .b = 0u },
        { .r = 0u,                .g = 0u,                .b = WS2812B_DIM_LEVEL },
    };
    const size_t fill_count = sizeof(fills) / sizeof(fills[0]);

    for (size_t idx = 0; idx < fill_count; idx++) {
        esp_err_t err = board_ws2812b_fill_rgb_to_buf(strip, fills[idx].r, fills[idx].g, fills[idx].b);
        if (err != ESP_OK) {
            return err;
        }

        err = board_ws2812b_refresh(strip);
        if (err != ESP_OK) {
            return err;
        }

        vTaskDelay(pdMS_TO_TICKS(WS2812B_PATTERN_HOLD_MS));
    }

    /* Light alternating note positions to verify multi-pixel buffer updates */
    esp_err_t err = board_ws2812b_clear_to_buf(strip);
    if (err != ESP_OK) {
        return err;
    }

    for (uint16_t i = 0; i < BOARD_WS2812B_LED_COUNT; i += 2u) {
        err = board_ws2812b_set_pixel_rgb_to_buf(strip, i, WS2812B_DIM_LEVEL, WS2812B_DIM_LEVEL, 0u);
        if (err != ESP_OK) {
            return err;
        }
    }

    err = board_ws2812b_refresh(strip);
    if (err != ESP_OK) {
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(WS2812B_PATTERN_HOLD_MS));

    err = board_ws2812b_clear_to_buf(strip);
    if (err != ESP_OK) {
        return err;
    }

    return board_ws2812b_refresh(strip);
}

esp_err_t bringup_ws2812b_run(void)
{
    bringup_stats_t stats = {0};
    board_ws2812b_t strip = {0};

    esp_err_t init_err = check_ws2812b_init_and_clear(&strip);
    record_check(&stats, "WS2812B init & clear (GPIO 43, 12 LEDs)", init_err);

    if (init_err == ESP_OK) {
        record_check(&stats, "WS2812B sequential C-B note walk", check_ws2812b_note_walk(&strip));
        record_check(&stats, "WS2812B color fill & alternating pattern", check_ws2812b_pattern(&strip));
    }

    esp_err_t deinit_err = board_ws2812b_deinit(&strip);
    record_check(&stats, "WS2812B RMT/buffer teardown", deinit_err);

    ESP_LOGI(TAG, "WS2812B bring-up summary: %d passed, %d failed", stats.passed, stats.failed);
    return (stats.failed == 0 && deinit_err == ESP_OK) ? ESP_OK : ESP_FAIL;
}
#include "bringup_ads1115.h"

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_ads1115.h"
#include "board_i2c.h"
#include "board_pins.h"

static const char *TAG = "bringup_ads1115";

#define ADS1115_BRINGUP_PORT         I2C_NUM_0
#define ADS1115_BRINGUP_FREQ_HZ      400000u
#define ADS1115_BRINGUP_PROBE_MS     50
#define ADS1115_LIVE_POLL_SAMPLES    40
#define ADS1115_LIVE_POLL_DELAY_MS   100

typedef struct {
    int passed;
    int failed;
} bringup_stats_t;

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

static esp_err_t check_ads1115_present(i2c_master_bus_handle_t bus)
{
    return board_i2c_probe_addr(bus, BOARD_I2C_ADDR_ADS1115, ADS1115_BRINGUP_PROBE_MS);
}

static esp_err_t check_ads1115_volume_channel(i2c_master_bus_handle_t bus)
{
    board_ads1115_t adc = {0};

    esp_err_t err = board_ads1115_init(&adc, bus, BOARD_I2C_ADDR_ADS1115, ADS1115_BRINGUP_FREQ_HZ, BOARD_ADS1115_FSR_4_096V);
    if (err != ESP_OK) {
        return err;
    }

    int16_t raw = 0;
    float mv = 0.0f;
    float norm = 0.0f;

    err = board_ads1115_read_raw_single(&adc, BOARD_ADS1115_CH_VOLUME, &raw);
    if (err != ESP_OK) {
        return err;
    }

    err = board_ads1115_read_mv_single(&adc, BOARD_ADS1115_CH_VOLUME, &mv);
    if (err != ESP_OK) {
        return err;
    }

    err = board_ads1115_read_norm_single(&adc, BOARD_ADS1115_CH_VOLUME, &norm);
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "  Initial volume reading -> raw=%d, mv=%.2f mV, norm=%.3f", (int)raw, mv, norm);
    ESP_LOGI(TAG, "  Turn volume pot now (%d samples every %d ms)...", ADS1115_LIVE_POLL_SAMPLES, ADS1115_LIVE_POLL_DELAY_MS);

    for (int i = 0; i < ADS1115_LIVE_POLL_SAMPLES; i++) {
        err = board_ads1115_read_raw_single(&adc, BOARD_ADS1115_CH_VOLUME, &raw);
        if (err != ESP_OK) {
            return err;
        }

        err = board_ads1115_read_mv_single(&adc, BOARD_ADS1115_CH_VOLUME, &mv);
        if (err != ESP_OK) {
            return err;
        }

        err = board_ads1115_read_norm_single(&adc, BOARD_ADS1115_CH_VOLUME, &norm);
        if (err != ESP_OK) {
            return err;
        }

        ESP_LOGI(TAG, "  [%02d/%02d] raw=%d | %.2f mV | norm=%.3f", i + 1, ADS1115_LIVE_POLL_SAMPLES, (int)raw, mv, norm);

        vTaskDelay(pdMS_TO_TICKS(ADS1115_LIVE_POLL_DELAY_MS));
    }

    return ESP_OK;
}

static esp_err_t check_ads1115_fsr_switch(i2c_master_bus_handle_t bus)
{
    board_ads1115_t adc = {0};

    esp_err_t err = board_ads1115_init(&adc, bus, BOARD_I2C_ADDR_ADS1115, ADS1115_BRINGUP_FREQ_HZ, BOARD_ADS1115_FSR_4_096V);
    if (err != ESP_OK) {
        return err;
    }

    err = board_ads1115_set_fsr(&adc, BOARD_ADS1115_FSR_2_048V);
    if (err != ESP_OK) {
        return err;
    }

    float mv_2v048 = 0.0f;
    err = board_ads1115_read_mv_single(&adc, BOARD_ADS1115_CH_VOLUME, &mv_2v048);
    if (err != ESP_OK) {
        return err;
    }

    err = board_ads1115_set_fsr(&adc, BOARD_ADS1115_FSR_4_096V);
    if (err != ESP_OK) {
        return err;
    }

    float mv_4v096 = 0.0f;
    err = board_ads1115_read_mv_single(&adc, BOARD_ADS1115_CH_VOLUME, &mv_4v096);
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "  ADS1115 FSR switch OK -> 2.048V FSR=%.2f mV, 4.096V FSR=%.2f mV",
             mv_2v048, mv_4v096);
    return ESP_OK;
}

esp_err_t bringup_ads1115_run(void)
{
    bringup_stats_t stats = {0};

    board_i2c_bus_config_t bus_cfg = {
        .port = ADS1115_BRINGUP_PORT,
        .sda_pin = (gpio_num_t)BOARD_PIN_I2C_SDA,
        .scl_pin = (gpio_num_t)BOARD_PIN_I2C_SCL,
        .clk_speed_hz = ADS1115_BRINGUP_FREQ_HZ,
        .enable_internal_pullup = true,
        .intr_priority = 0,
    };

    i2c_master_bus_handle_t bus = NULL;
    esp_err_t err = board_i2c_bus_init(&bus_cfg, &bus);
    record_check(&stats, "I2C master bus init", err);
    if (err != ESP_OK) {
        return err;
    }

    record_check(&stats, "ADS1115 probe (0x48)", check_ads1115_present(bus));
    record_check(&stats, "ADS1115 volume single-shot reads", check_ads1115_volume_channel(bus));
    record_check(&stats, "ADS1115 FSR gain switching", check_ads1115_fsr_switch(bus));

    esp_err_t deinit_err = board_i2c_bus_deinit(bus);
    record_check(&stats, "I2C master bus teardown", deinit_err);

    ESP_LOGI(TAG, "ADS1115 bring-up summary: %d passed, %d failed", stats.passed, stats.failed);
    return (stats.failed == 0 && deinit_err == ESP_OK) ? ESP_OK : ESP_FAIL;
}
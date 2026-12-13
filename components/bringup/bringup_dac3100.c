#include "bringup_dac3100.h"

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "driver/i2s_std.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_dac3100.h"
#include "board_i2c.h"
#include "board_pins.h"

static const char *TAG = "bringup_dac3100";

#define DAC3100_BRINGUP_PORT        I2C_NUM_0
#define DAC3100_BRINGUP_FREQ_HZ     400000u
#define DAC3100_BRINGUP_PROBE_MS    50
#define DAC3100_JACK_POLL_SAMPLES   40
#define DAC3100_JACK_POLL_DELAY_MS  100
#define DAC3100_SAMPLE_RATE_HZ      48000u
#define DAC3100_TONE_FREQ_HZ        440.0f
#define DAC3100_TONE_SAMPLES        128u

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

static esp_err_t check_dac3100_present(i2c_master_bus_handle_t bus)
{
    return board_i2c_probe_addr(bus, BOARD_I2C_ADDR_TLV320DAC3100, DAC3100_BRINGUP_PROBE_MS);
}

static esp_err_t check_dac3100_controls(i2c_master_bus_handle_t bus)
{
    board_dac3100_t dac = {0};
    board_dac3100_cfg_t cfg = {
        .addr_7bit = BOARD_I2C_ADDR_TLV320DAC3100,
        .scl_speed_hz = DAC3100_BRINGUP_FREQ_HZ,
        .out = BOARD_DAC3100_OUT_SPEAKER,
        .enable_jack_detect = true,
        .auto_jack_switch = false,
    };

    esp_err_t err = board_dac3100_init(&dac, bus, &cfg);
    if (err != ESP_OK) {
        return err;
    }

    err = board_dac3100_set_volume_norm(&dac, 0.5f);
    if (err != ESP_OK) {
        return err;
    }

    err = board_dac3100_set_mute(&dac, true);
    if (err != ESP_OK) {
        return err;
    }

    err = board_dac3100_set_mute(&dac, false);
    if (err != ESP_OK) {
        return err;
    }

    err = board_dac3100_set_output(&dac, BOARD_DAC3100_OUT_HEADPHONE);
    if (err != ESP_OK) {
        return err;
    }

    err = board_dac3100_set_output(&dac, BOARD_DAC3100_OUT_BOTH);
    if (err != ESP_OK) {
        return err;
    }

    err = board_dac3100_set_output(&dac, BOARD_DAC3100_OUT_SPEAKER);
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "  DAC3100 volume, mute, and output routing (speaker/headphone/both) OK");
    return ESP_OK;
}

static esp_err_t init_dac3100_i2s_tx(i2s_chan_handle_t *tx_chan)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    esp_err_t err = i2s_new_channel(&chan_cfg, tx_chan, NULL);
    if (err != ESP_OK) {
        return err;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(DAC3100_SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = (gpio_num_t)BOARD_PIN_DAC_I2S_BCK,
            .ws = (gpio_num_t)BOARD_PIN_DAC_I2S_WSEL,
            .dout = (gpio_num_t)BOARD_PIN_DAC_I2S_DIN,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    err = i2s_channel_init_std_mode(*tx_chan, &std_cfg);
    if (err != ESP_OK) {
        i2s_del_channel(*tx_chan);
        return err;
    }

    return i2s_channel_enable(*tx_chan);
}

static esp_err_t check_dac3100_tone_and_jack_switch(i2c_master_bus_handle_t bus)
{
    board_dac3100_t dac = {0};
    board_dac3100_cfg_t cfg = {
        .addr_7bit = BOARD_I2C_ADDR_TLV320DAC3100,
        .scl_speed_hz = DAC3100_BRINGUP_FREQ_HZ,
        .out = BOARD_DAC3100_OUT_SPEAKER,
        .enable_jack_detect = true,
        .auto_jack_switch = true,
    };

    esp_err_t err = board_dac3100_init(&dac, bus, &cfg);
    if (err != ESP_OK) {
        return err;
    }

    i2s_chan_handle_t tx_chan = NULL;
    err = init_dac3100_i2s_tx(&tx_chan);
    if (err != ESP_OK) {
        return err;
    }

    int16_t pcm[DAC3100_TONE_SAMPLES * 2] = {0};
    for (size_t i = 0; i < DAC3100_TONE_SAMPLES; i++) {
        float phase = (2.0f * (float)M_PI * DAC3100_TONE_FREQ_HZ * (float)i) /
                      (float)DAC3100_SAMPLE_RATE_HZ;
        int16_t sample = (int16_t)(sinf(phase) * 12000.0f);
        pcm[i * 2] = sample;
        pcm[i * 2 + 1] = sample;
    }

    ESP_LOGI(TAG, "  Playing %.0f Hz tone — plug/unplug headphones (%d steps)...",
             DAC3100_TONE_FREQ_HZ, DAC3100_JACK_POLL_SAMPLES);

    for (int i = 0; i < DAC3100_JACK_POLL_SAMPLES; i++) {
        bool detected = false;
        err = board_dac3100_read_headset_detected(&dac, &detected);
        if (err != ESP_OK) {
            goto cleanup_i2s;
        }

        bool changed = false;
        err = board_dac3100_update_auto_output(&dac, &changed);
        if (err != ESP_OK) {
            goto cleanup_i2s;
        }

        size_t written = 0;
        err = i2s_channel_write(tx_chan, pcm, sizeof(pcm), &written, pdMS_TO_TICKS(50));
        if (err != ESP_OK) {
            goto cleanup_i2s;
        }

        ESP_LOGI(TAG, "  [%02d/%02d] headset_detected=%d, active_out=%d",
                 i + 1, DAC3100_JACK_POLL_SAMPLES, (int)detected, (int)dac.out);

        vTaskDelay(pdMS_TO_TICKS(DAC3100_JACK_POLL_DELAY_MS));
    }

    err = board_dac3100_set_jack_detect(&dac, true, false);
    if (err == ESP_OK) {
        err = board_dac3100_set_output(&dac, BOARD_DAC3100_OUT_SPEAKER);
    }

cleanup_i2s:
    i2s_channel_disable(tx_chan);
    i2s_del_channel(tx_chan);
    return err;
}

esp_err_t bringup_dac3100_run(void)
{
    bringup_stats_t stats = {0};

    board_i2c_bus_config_t bus_cfg = {
        .port = DAC3100_BRINGUP_PORT,
        .sda_pin = (gpio_num_t)BOARD_PIN_I2C_SDA,
        .scl_pin = (gpio_num_t)BOARD_PIN_I2C_SCL,
        .clk_speed_hz = DAC3100_BRINGUP_FREQ_HZ,
        .enable_internal_pullup = true,
        .intr_priority = 0,
    };

    i2c_master_bus_handle_t bus = NULL;
    esp_err_t err = board_i2c_bus_init(&bus_cfg, &bus);
    record_check(&stats, "I2C master bus init", err);
    if (err != ESP_OK) {
        return err;
    }

    record_check(&stats, "DAC3100 address probe (0x18)", check_dac3100_present(bus));
    record_check(&stats, "DAC3100 volume, mute & output routing", check_dac3100_controls(bus));
    record_check(&stats, "DAC3100 headset detection & auto-switch with test tone", check_dac3100_tone_and_jack_switch(bus));

    esp_err_t deinit_err = board_i2c_bus_deinit(bus);
    record_check(&stats, "I2C master bus teardown", deinit_err);

    ESP_LOGI(TAG, "DAC3100 bring-up summary: %d passed, %d failed", stats.passed, stats.failed);
    return (stats.failed == 0 && deinit_err == ESP_OK) ? ESP_OK : ESP_FAIL;
}
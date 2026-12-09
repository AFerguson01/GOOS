#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_DAC3100_DEFAULT_ADDR_7BIT   0x18u
#define BOARD_DAC3100_DEFAULT_SCL_HZ    400000u

typedef enum {
    BOARD_DAC3100_OUT_HEADPHONE = 0,
    BOARD_DAC3100_OUT_SPEAKER,
    BOARD_DAC3100_OUT_BOTH,
} board_dac3100_out_t;

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t addr_7bit;
    uint8_t current_page;      /* 0xFFu indicates unknown page until first select */
    board_dac3100_out_t out;
    bool muted;
    bool auto_jack_switch;     /* True when auto-switching between headphone and speaker is enabled */
    bool headset_detected;     /* Latest detected headset/plug status */
} board_dac3100_t;

typedef struct {
    uint8_t addr_7bit;         /* 0 uses BOARD_DAC3100_DEFAULT_ADDR_7BIT */
    uint32_t scl_speed_hz;     /* 0 uses BOARD_DAC3100_DEFAULT_SCL_HZ */
    board_dac3100_out_t out;
    bool enable_jack_detect;   /* Enable TLV320DAC3100 headset detection hardware */
    bool auto_jack_switch;     /* Automatically switch output on headset plug/unplug */
} board_dac3100_cfg_t;

esp_err_t board_dac3100_init(board_dac3100_t *dac,
                               i2c_master_bus_handle_t bus,
                               const board_dac3100_cfg_t *cfg);

esp_err_t board_dac3100_set_volume_norm(board_dac3100_t *dac, float vol_norm);

esp_err_t board_dac3100_set_mute(board_dac3100_t *dac, bool mute);

esp_err_t board_dac3100_set_output(board_dac3100_t *dac, board_dac3100_out_t out);

esp_err_t board_dac3100_set_jack_detect(board_dac3100_t *dac, bool enable, bool auto_switch);

esp_err_t board_dac3100_read_headset_detected(board_dac3100_t *dac, bool *out_detected);

esp_err_t board_dac3100_update_auto_output(board_dac3100_t *dac, bool *out_changed);

#ifdef __cplusplus
}
#endif
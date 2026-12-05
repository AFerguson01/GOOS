#pragma once

#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BOARD_ADS1115_FSR_6_144V = 0, /* +/-6.144 V (0.1875 mV/LSB) */
    BOARD_ADS1115_FSR_4_096V,     /* +/-4.096 V (0.125 mV/LSB)  */
    BOARD_ADS1115_FSR_2_048V,     /* +/-2.048 V (0.0625 mV/LSB) */
    BOARD_ADS1115_FSR_1_024V,     /* +/-1.024 V (0.03125 mV/LSB)*/
    BOARD_ADS1115_FSR_0_512V,     /* +/-0.512 V (0.015625 mV/LSB)*/
    BOARD_ADS1115_FSR_0_256V,     /* +/-0.256 V (0.0078125 mV/LSB)*/
} board_ads1115_fsr_t;

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t addr_7bit;
    board_ads1115_fsr_t fsr;
} board_ads1115_t;

esp_err_t board_ads1115_init(board_ads1115_t *adc,
                              i2c_master_bus_handle_t bus,
                              uint8_t addr_7bit,
                              uint32_t scl_speed_hz,
                              board_ads1115_fsr_t fsr);

esp_err_t board_ads1115_set_fsr(board_ads1115_t *adc, board_ads1115_fsr_t fsr);

esp_err_t board_ads1115_read_raw_single(board_ads1115_t *adc, uint8_t channel, int16_t *out_raw);
esp_err_t board_ads1115_read_mv_single(board_ads1115_t *adc, uint8_t channel, float *out_mv);
esp_err_t board_ads1115_read_norm_single(board_ads1115_t *adc, uint8_t channel, float *out_norm);

#ifdef __cplusplus
}
#endif
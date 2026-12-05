#include "board_ads1115.h"
#include "board_i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "board_ads1115";

/* ADS1115 register pointer addresses */
#define ADS1115_REG_CONVERSION 0x00u
#define ADS1115_REG_CONFIG     0x01u

/* Config register bit masks and fields */
#define ADS1115_CFG_OS_START        (1u << 15)
#define ADS1115_CFG_OS_NOT_BUSY     (1u << 15)
#define ADS1115_CFG_MUX_SHIFT       12u
#define ADS1115_CFG_PGA_SHIFT       9u
#define ADS1115_CFG_MODE_SINGLE     (1u << 8)
#define ADS1115_CFG_DR_128SPS       (4u << 5)
#define ADS1115_CFG_COMP_QUE_DIS    0x0003u

#define ADS1115_I2C_TIMEOUT_MS      50
#define ADS1115_CONV_TIMEOUT_US     25000

static esp_err_t ads_fsr_to_pga_and_mv(board_ads1115_fsr_t fsr, uint16_t *out_pga_bits, float *out_fs_mv)
{
    if (out_pga_bits == NULL || out_fs_mv == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    switch (fsr) {
        case BOARD_ADS1115_FSR_6_144V:
            *out_pga_bits = (0u << ADS1115_CFG_PGA_SHIFT);
            *out_fs_mv = 6144.0f;
            return ESP_OK;
        case BOARD_ADS1115_FSR_4_096V:
            *out_pga_bits = (1u << ADS1115_CFG_PGA_SHIFT);
            *out_fs_mv = 4096.0f;
            return ESP_OK;
        case BOARD_ADS1115_FSR_2_048V:
            *out_pga_bits = (2u << ADS1115_CFG_PGA_SHIFT);
            *out_fs_mv = 2048.0f;
            return ESP_OK;
        case BOARD_ADS1115_FSR_1_024V:
            *out_pga_bits = (3u << ADS1115_CFG_PGA_SHIFT);
            *out_fs_mv = 1024.0f;
            return ESP_OK;
        case BOARD_ADS1115_FSR_0_512V:
            *out_pga_bits = (4u << ADS1115_CFG_PGA_SHIFT);
            *out_fs_mv = 512.0f;
            return ESP_OK;
        case BOARD_ADS1115_FSR_0_256V:
            *out_pga_bits = (5u << ADS1115_CFG_PGA_SHIFT);
            *out_fs_mv = 256.0f;
            return ESP_OK;
        default:
            return ESP_ERR_INVALID_ARG;
    }
}

static esp_err_t ads_channel_to_mux_single(uint8_t channel, uint16_t *out_mux_bits)
{
    if (out_mux_bits == NULL || channel > 3u) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Single-ended AINx vs GND corresponds to MUX[2:0] = 0b100-0b111 (4-7) */
    uint16_t mux_code = (uint16_t)(4u + channel);
    *out_mux_bits = (uint16_t)(mux_code << ADS1115_CFG_MUX_SHIFT);
    return ESP_OK;
}

static esp_err_t ads_write_reg16(const board_ads1115_t *adc, uint8_t reg, uint16_t val)
{
    if (adc == NULL || adc->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* ADS1115 expects big-endian 16-bit register values: MSB first, LSB second */
    uint8_t buf[3] = {
        reg,
        (uint8_t)((val >> 8) & 0xFFu),
        (uint8_t)(val & 0xFFu),
    };

    return i2c_master_transmit(adc->dev, buf, sizeof(buf), ADS1115_I2C_TIMEOUT_MS);
}

static esp_err_t ads_read_reg16(const board_ads1115_t *adc, uint8_t reg, uint16_t *out_val)
{
    if (adc == NULL || adc->dev == NULL || out_val == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t rx[2] = { 0 };
    esp_err_t err = i2c_master_transmit_receive(adc->dev, &reg, 1, rx, sizeof(rx), ADS1115_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    *out_val = (uint16_t)(((uint16_t)rx[0] << 8) | (uint16_t)rx[1]);
    return ESP_OK;
}

esp_err_t board_ads1115_init(board_ads1115_t *adc,
                              i2c_master_bus_handle_t bus,
                              uint8_t addr_7bit,
                              uint32_t scl_speed_hz,
                              board_ads1115_fsr_t fsr)
{
    if (adc == NULL || bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t pga_bits = 0;
    float fs_mv = 0.0f;
    esp_err_t err = ads_fsr_to_pga_and_mv(fsr, &pga_bits, &fs_mv);
    if (err != ESP_OK) {
        return err;
    }

    adc->addr_7bit = addr_7bit;
    adc->fsr = fsr;
    adc->dev = NULL;

    err = board_i2c_add_device(bus, addr_7bit, scl_speed_hz, &adc->dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ADS1115 at 0x%02X: %s", addr_7bit, esp_err_to_name(err));
        return err;
    }

    /* Set initial config: AIN0 single-ended, single-shot, 128 SPS, comparator disabled */
    uint16_t cfg = (uint16_t)((4u << ADS1115_CFG_MUX_SHIFT) |
                              pga_bits |
                              ADS1115_CFG_MODE_SINGLE |
                              ADS1115_CFG_DR_128SPS |
                              ADS1115_CFG_COMP_QUE_DIS);

    err = ads_write_reg16(adc, ADS1115_REG_CONFIG, cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write initial config to ADS1115: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "ADS1115 ready at 0x%02X (FSR +/-%.0f mV)", addr_7bit, fs_mv);
    return ESP_OK;
}

esp_err_t board_ads1115_set_fsr(board_ads1115_t *adc, board_ads1115_fsr_t fsr)
{
    if (adc == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (fsr < BOARD_ADS1115_FSR_6_144V || fsr > BOARD_ADS1115_FSR_0_256V) {
        return ESP_ERR_INVALID_ARG;
    }

    adc->fsr = fsr;
    return ESP_OK;
}

esp_err_t board_ads1115_read_raw_single(board_ads1115_t *adc, uint8_t channel, int16_t *out_raw)
{
    if (adc == NULL || adc->dev == NULL || out_raw == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t mux_bits = 0;
    esp_err_t err = ads_channel_to_mux_single(channel, &mux_bits);
    if (err != ESP_OK) {
        return err;
    }

    uint16_t pga_bits = 0;
    float fs_mv = 0.0f;
    err = ads_fsr_to_pga_and_mv(adc->fsr, &pga_bits, &fs_mv);
    if (err != ESP_OK) {
        return err;
    }

    uint16_t cfg = (uint16_t)(ADS1115_CFG_OS_START |
                              mux_bits |
                              pga_bits |
                              ADS1115_CFG_MODE_SINGLE |
                              ADS1115_CFG_DR_128SPS |
                              ADS1115_CFG_COMP_QUE_DIS);

    err = ads_write_reg16(adc, ADS1115_REG_CONFIG, cfg);
    if (err != ESP_OK) {
        return err;
    }

    int64_t start_us = esp_timer_get_time();
    while (true) {
        uint16_t status = 0;
        err = ads_read_reg16(adc, ADS1115_REG_CONFIG, &status);
        if (err != ESP_OK) {
            return err;
        }

        if ((status & ADS1115_CFG_OS_NOT_BUSY) != 0u) {
            break;
        }

        if ((esp_timer_get_time() - start_us) > ADS1115_CONV_TIMEOUT_US) {
            return ESP_ERR_TIMEOUT;
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }

    uint16_t raw_u16 = 0;
    err = ads_read_reg16(adc, ADS1115_REG_CONVERSION, &raw_u16);
    if (err != ESP_OK) {
        return err;
    }

    *out_raw = (int16_t)raw_u16;
    return ESP_OK;
}

esp_err_t board_ads1115_read_mv_single(board_ads1115_t *adc, uint8_t channel, float *out_mv)
{
    if (out_mv == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t pga_bits = 0;
    float fs_mv = 0.0f;
    esp_err_t err = ads_fsr_to_pga_and_mv(adc->fsr, &pga_bits, &fs_mv);
    if (err != ESP_OK) {
        return err;
    }

    int16_t raw = 0;
    err = board_ads1115_read_raw_single(adc, channel, &raw);
    if (err != ESP_OK) {
        return err;
    }

    /* Full-scale positive code is 32768 (2^15) for bipolar PGA scale */
    *out_mv = ((float)raw / 32768.0f) * fs_mv;
    return ESP_OK;
}

esp_err_t board_ads1115_read_norm_single(board_ads1115_t *adc, uint8_t channel, float *out_norm)
{
    if (out_norm == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    int16_t raw = 0;
    esp_err_t err = board_ads1115_read_raw_single(adc, channel, &raw);
    if (err != ESP_OK) {
        return err;
    }

    if (raw <= 0) {
        *out_norm = 0.0f;
        return ESP_OK;
    }

    /* Clamp to 32767 (max positive 16-bit count) so volume sweeps cleanly to 1.0 */
    float norm = (float)raw / 32767.0f;
    if (norm > 1.0f) {
        norm = 1.0f;
    }

    *out_norm = norm;
    return ESP_OK;
}
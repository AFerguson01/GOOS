#include "board_dac3100.h"

#include <math.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "board_dac3100";

#define DAC3100_REG_PAGE_SELECT     0x00u
#define DAC3100_PAGE_UNKNOWN        0xFFu
#define DAC3100_I2C_TIMEOUT_MS      100

/* Page 0 registers */
#define DAC3100_P0_SW_RESET         0x01u
#define DAC3100_P0_CLK_MUX_1        0x04u
#define DAC3100_P0_PLL_P_R          0x05u
#define DAC3100_P0_PLL_J            0x06u
#define DAC3100_P0_PLL_D_MSB        0x07u
#define DAC3100_P0_PLL_D_LSB        0x08u
#define DAC3100_P0_NDAC             0x0Bu
#define DAC3100_P0_MDAC             0x0Cu
#define DAC3100_P0_DOSR_MSB         0x0Du
#define DAC3100_P0_DOSR_LSB         0x0Eu
#define DAC3100_P0_IFACE_CTRL_1     0x1Bu
#define DAC3100_P0_INTR_FLAG_2      0x2Cu
#define DAC3100_P0_HEADSET_STATUS   0x2Eu
#define DAC3100_P0_DAC_DATA_PATH    0x3Fu
#define DAC3100_P0_DAC_MUTE_CTRL    0x40u
#define DAC3100_P0_DAC_VOL_L        0x41u
#define DAC3100_P0_DAC_VOL_R        0x42u
#define DAC3100_P0_HEADSET_DETECT   0x43u

/* Page 0 bit masks */
#define DAC3100_HS_DETECT_EN_MASK   0x80u /* D7: Headset detection enable */
#define DAC3100_HS_DEBOUNCE_MASK    0x1Cu /* D4-D2: Headset insertion debounce */
#define DAC3100_HS_DEBOUNCE_128MS   (2u << 2)
#define DAC3100_HS_STATUS_MASK      0x10u /* D4: Instantaneous headset insertion status */

/* Page 1 registers */
#define DAC3100_P1_HP_DRIVERS       0x1Fu
#define DAC3100_P1_SPK_AMP_CTRL_1   0x20u

static esp_err_t dac_select_page(board_dac3100_t *dac, uint8_t page)
{
    if (dac == NULL || dac->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (dac->current_page == page) {
        return ESP_OK;
    }

    uint8_t tx[2] = { DAC3100_REG_PAGE_SELECT, page };
    esp_err_t err = i2c_master_transmit(dac->dev, tx, sizeof(tx), DAC3100_I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        dac->current_page = page;
    }
    return err;
}

static esp_err_t dac_write_u8(board_dac3100_t *dac, uint8_t page, uint8_t reg, uint8_t val)
{
    esp_err_t err = dac_select_page(dac, page);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t tx[2] = { reg, val };
    return i2c_master_transmit(dac->dev, tx, sizeof(tx), DAC3100_I2C_TIMEOUT_MS);
}

static esp_err_t dac_read_u8(board_dac3100_t *dac, uint8_t page, uint8_t reg, uint8_t *out_val)
{
    if (out_val == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = dac_select_page(dac, page);
    if (err != ESP_OK) {
        return err;
    }

    return i2c_master_transmit_receive(dac->dev, &reg, 1, out_val, 1, DAC3100_I2C_TIMEOUT_MS);
}

static esp_err_t dac_update_bits_u8(board_dac3100_t *dac, uint8_t page, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t current = 0;
    esp_err_t err = dac_read_u8(dac, page, reg, &current);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t updated = (uint8_t)((current & (uint8_t)~mask) | (val & mask));
    if (updated == current) {
        return ESP_OK;
    }

    return dac_write_u8(dac, page, reg, updated);
}

static uint8_t dac_norm_to_digital_gain_u8(float vol_norm)
{
    if (vol_norm <= 0.0f) {
        return 0x81u; /* -63.5 dB */
    }
    if (vol_norm >= 1.0f) {
        return 0x00u; /* 0.0 dB */
    }

    float db = -63.5f * (1.0f - vol_norm);
    int steps = (int)lroundf(db * 2.0f);
    if (steps < -127) {
        steps = -127;
    } else if (steps > 0) {
        steps = 0;
    }
    return (uint8_t)(steps & 0xFF);
}

esp_err_t board_dac3100_init(board_dac3100_t *dac, i2c_master_bus_handle_t bus, const board_dac3100_cfg_t *cfg)
{
    if (dac == NULL || bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t addr = (cfg != NULL && cfg->addr_7bit != 0) ? cfg->addr_7bit : BOARD_DAC3100_DEFAULT_ADDR_7BIT;
    uint32_t scl_hz = (cfg != NULL && cfg->scl_speed_hz != 0) ? cfg->scl_speed_hz : BOARD_DAC3100_DEFAULT_SCL_HZ;
    board_dac3100_out_t out = (cfg != NULL) ? cfg->out : BOARD_DAC3100_OUT_SPEAKER;
    bool enable_jack = (cfg != NULL) ? cfg->enable_jack_detect : false;
    bool auto_jack = (cfg != NULL) ? cfg->auto_jack_switch : false;

    *dac = (board_dac3100_t){
        .dev = NULL,
        .addr_7bit = addr,
        .current_page = DAC3100_PAGE_UNKNOWN,
        .out = out,
        .muted = false,
        .auto_jack_switch = false,
        .headset_detected = false,
    };

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = scl_hz,
    };

    esp_err_t err = i2c_master_bus_add_device(bus, &dev_cfg, &dac->dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add DAC3100 on I2C (addr 0x%02X): %s", addr, esp_err_to_name(err));
        return err;
    }

    /* Software reset on Page 0; returns active page to 0 */
    err = dac_write_u8(dac, 0, DAC3100_P0_SW_RESET, 0x01u);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Software reset failed: %s", esp_err_to_name(err));
        return err;
    }
    dac->current_page = 0;
    vTaskDelay(pdMS_TO_TICKS(10));

    /* I2S mode, 16-bit word length, BCLK/WCLK inputs */
    err = dac_write_u8(dac, 0, DAC3100_P0_IFACE_CTRL_1, 0x00u);
    if (err != ESP_OK) {
        return err;
    }

    /* PLL_CLKIN = BCLK (0x01 << 2) | CODEC_CLKIN = PLL_CLK (0x03) -> 0x07 */
    err = dac_write_u8(dac, 0, DAC3100_P0_CLK_MUX_1, 0x07u);
    if (err != ESP_OK) {
        return err;
    }

    /* PLL setup for 1.4112 MHz BCLK -> 44.1 kHz fs: P=1, R=3, J=20, D=0 */
    err = dac_write_u8(dac, 0, DAC3100_P0_PLL_P_R, 0x93u); /* PLL power up + P=1 + R=3 */
    if (err != ESP_OK) {
        return err;
    }
    err = dac_write_u8(dac, 0, DAC3100_P0_PLL_J, 20u);
    if (err != ESP_OK) {
        return err;
    }
    err = dac_write_u8(dac, 0, DAC3100_P0_PLL_D_MSB, 0x00u);
    if (err != ESP_OK) {
        return err;
    }
    err = dac_write_u8(dac, 0, DAC3100_P0_PLL_D_LSB, 0x00u);
    if (err != ESP_OK) {
        return err;
    }

    /* DAC dividers: NDAC=5 (0x85), MDAC=3 (0x83), DOSR=128 (0x0080) */
    err = dac_write_u8(dac, 0, DAC3100_P0_NDAC, 0x85u);
    if (err != ESP_OK) {
        return err;
    }
    err = dac_write_u8(dac, 0, DAC3100_P0_MDAC, 0x83u);
    if (err != ESP_OK) {
        return err;
    }
    err = dac_write_u8(dac, 0, DAC3100_P0_DOSR_MSB, 0x00u);
    if (err != ESP_OK) {
        return err;
    }
    err = dac_write_u8(dac, 0, DAC3100_P0_DOSR_LSB, 0x80u);
    if (err != ESP_OK) {
        return err;
    }

    /* Left & Right DAC channels powered up + mono L+R mix into Left path */
    err = dac_write_u8(dac, 0, DAC3100_P0_DAC_DATA_PATH, 0xB4u);
    if (err != ESP_OK) {
        return err;
    }

    /* Moderate initial digital gain (-12 dB -> 0xE8) */
    err = dac_write_u8(dac, 0, DAC3100_P0_DAC_VOL_L, 0xE8u);
    if (err != ESP_OK) {
        return err;
    }
    err = dac_write_u8(dac, 0, DAC3100_P0_DAC_VOL_R, 0xE8u);
    if (err != ESP_OK) {
        return err;
    }

    err = board_dac3100_set_output(dac, out);
    if (err != ESP_OK) {
        return err;
    }

    err = board_dac3100_set_mute(dac, false);
    if (err != ESP_OK) {
        return err;
    }

    if (enable_jack || auto_jack) {
        err = board_dac3100_set_jack_detect(dac, true, auto_jack);
        if (err != ESP_OK) {
            return err;
        }
        err = board_dac3100_update_auto_output(dac, NULL);
        if (err != ESP_OK) {
            return err;
        }
    }

    ESP_LOGI(TAG, "DAC3100 initialized at 0x%02X (BCLK PLL -> 44.1 kHz, auto_jack=%d)", dac->addr_7bit, (int)dac->auto_jack_switch);
    return ESP_OK;
}

esp_err_t board_dac3100_set_volume_norm(board_dac3100_t *dac, float vol_norm)
{
    if (dac == NULL || dac->dev == NULL || isnan(vol_norm)) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t gain = dac_norm_to_digital_gain_u8(vol_norm);
    esp_err_t err = dac_write_u8(dac, 0, DAC3100_P0_DAC_VOL_L, gain);
    if (err != ESP_OK) {
        return err;
    }

    return dac_write_u8(dac, 0, DAC3100_P0_DAC_VOL_R, gain);
}

esp_err_t board_dac3100_set_mute(board_dac3100_t *dac, bool mute)
{
    if (dac == NULL || dac->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t mute_bits = mute ? 0x0Cu : 0x00u;
    esp_err_t err = dac_update_bits_u8(dac, 0, DAC3100_P0_DAC_MUTE_CTRL, 0x0Cu, mute_bits);
    if (err == ESP_OK) {
        dac->muted = mute;
    }
    return err;
}

esp_err_t board_dac3100_set_output(board_dac3100_t *dac, board_dac3100_out_t out)
{
    if (dac == NULL || dac->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    bool enable_hp = (out == BOARD_DAC3100_OUT_HEADPHONE || out == BOARD_DAC3100_OUT_BOTH);
    bool enable_spk = (out == BOARD_DAC3100_OUT_SPEAKER || out == BOARD_DAC3100_OUT_BOTH);

    uint8_t hp_val = enable_hp ? 0xC0u : 0x00u;
    esp_err_t err = dac_update_bits_u8(dac, 1, DAC3100_P1_HP_DRIVERS, 0xC0u, hp_val);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t spk_val = enable_spk ? 0x80u : 0x00u;
    err = dac_update_bits_u8(dac, 1, DAC3100_P1_SPK_AMP_CTRL_1, 0x80u, spk_val);
    if (err != ESP_OK) {
        return err;
    }

    dac->out = out;
    return ESP_OK;
}

esp_err_t board_dac3100_set_jack_detect(board_dac3100_t *dac, bool enable, bool auto_switch)
{
    if (dac == NULL || dac->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    bool hw_enable = enable || auto_switch;
    uint8_t mask = (uint8_t)(DAC3100_HS_DETECT_EN_MASK | DAC3100_HS_DEBOUNCE_MASK);
    uint8_t val = hw_enable ? (uint8_t)(DAC3100_HS_DETECT_EN_MASK | DAC3100_HS_DEBOUNCE_128MS) : 0x00u;

    esp_err_t err = dac_update_bits_u8(dac, 0, DAC3100_P0_HEADSET_DETECT, mask, val);
    if (err != ESP_OK) {
        return err;
    }

    /* Clear any sticky headset event flag on Page 0 Reg 44 */
    uint8_t flags = 0;
    (void)dac_read_u8(dac, 0, DAC3100_P0_INTR_FLAG_2, &flags);

    dac->auto_jack_switch = hw_enable ? auto_switch : false;
    return ESP_OK;
}

esp_err_t board_dac3100_read_headset_detected(board_dac3100_t *dac, bool *out_detected)
{
    if (dac == NULL || dac->dev == NULL || out_detected == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t status = 0;
    esp_err_t err = dac_read_u8(dac, 0, DAC3100_P0_HEADSET_STATUS, &status);
    if (err != ESP_OK) {
        return err;
    }

    bool detected = ((status & DAC3100_HS_STATUS_MASK) != 0u);
    dac->headset_detected = detected;
    *out_detected = detected;
    return ESP_OK;
}

esp_err_t board_dac3100_update_auto_output(board_dac3100_t *dac, bool *out_changed)
{
    if (dac == NULL || dac->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (out_changed != NULL) {
        *out_changed = false;
    }

    bool detected = false;
    esp_err_t err = board_dac3100_read_headset_detected(dac, &detected);
    if (err != ESP_OK) {
        return err;
    }

    if (!dac->auto_jack_switch) {
        return ESP_OK;
    }

    board_dac3100_out_t target_out = detected ? BOARD_DAC3100_OUT_HEADPHONE : BOARD_DAC3100_OUT_SPEAKER;
    if (dac->out == target_out) {
        return ESP_OK;
    }

    err = board_dac3100_set_output(dac, target_out);
    if (err != ESP_OK) {
        return err;
    }

    if (out_changed != NULL) {
        *out_changed = true;
    }

    ESP_LOGI(TAG, "Auto-switched output to %s (headset_detected=%d)",
             detected ? "HEADPHONE" : "SPEAKER", (int)detected);
    return ESP_OK;
}
#include "bringup_i2c.h"

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"

#include "board_ads1115.h"
#include "board_dac3100.h"
#include "board_mcp23017.h"
#include "board_i2c.h"
#include "board_pins.h"

static const char *TAG = "bringup_i2c";

#define I2C_BRINGUP_PORT        I2C_NUM_0
#define I2C_BRINGUP_FREQ_HZ     400000u
#define I2C_BRINGUP_PROBE_MS    50
#define MCP23017_PORT_A         0u
#define MCP23017_PORT_B         1u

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

static esp_err_t check_bus_scan(i2c_master_bus_handle_t bus)
{
    int found = 0;
    bool saw_ads = false;
    bool saw_dac = false;
    bool saw_u3 = false;
    bool saw_u6 = false;

    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        if (board_i2c_probe_addr(bus, addr, I2C_BRINGUP_PROBE_MS) == ESP_OK) {
            found++;
            ESP_LOGI(TAG, "  I2C device ACK at 0x%02X", addr);
            if (addr == BOARD_I2C_ADDR_ADS1115) saw_ads = true;
            if (addr == BOARD_I2C_ADDR_TLV320DAC3100) saw_dac = true;
            if (addr == BOARD_I2C_ADDR_MCP23017_U3) saw_u3 = true;
            if (addr == BOARD_I2C_ADDR_MCP23017_U6) saw_u6 = true;
        }
    }

    ESP_LOGI(TAG, "Bus scan complete: %d devices (ADS1115=%d, DAC3100=%d, U3_0x20=%d, U6_0x21=%d)",
             found, saw_ads, saw_dac, saw_u3, saw_u6);

    if (!saw_ads || !saw_dac || !saw_u3 || !saw_u6) {
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

static esp_err_t check_ads1115_ain0(i2c_master_bus_handle_t bus)
{
    board_ads1115_t adc = {0};

    esp_err_t err = board_ads1115_init(&adc, bus, BOARD_I2C_ADDR_ADS1115, I2C_BRINGUP_FREQ_HZ, BOARD_ADS1115_FSR_4_096V);
    if (err != ESP_OK) {
        return err;
    }

    int16_t raw = 0;
    float mv = 0.0f;
    float norm = 0.0f;

    err = board_ads1115_read_raw_single(&adc, BOARD_ADS1115_CH_VOLUME, &raw);
    if (err != ESP_OK) return err;

    err = board_ads1115_read_mv_single(&adc, BOARD_ADS1115_CH_VOLUME, &mv);
    if (err != ESP_OK) return err;

    err = board_ads1115_read_norm_single(&adc, BOARD_ADS1115_CH_VOLUME, &norm);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "  ADS1115 AIN0 -> raw=%d, mv=%.2f mV, norm=%.3f", (int)raw, mv, norm);
    return ESP_OK;
}

static esp_err_t check_dac3100_control(i2c_master_bus_handle_t bus)
{
    board_dac3100_t dac = {0};
    board_dac3100_cfg_t cfg = {
        .addr_7bit = BOARD_I2C_ADDR_TLV320DAC3100,
        .scl_speed_hz = I2C_BRINGUP_FREQ_HZ,
        .out = BOARD_DAC3100_OUT_SPEAKER,
        .enable_jack_detect = true,
        .auto_jack_switch = false,
    };

    esp_err_t err = board_dac3100_init(&dac, bus, &cfg);
    if (err != ESP_OK) return err;

    err = board_dac3100_set_volume_norm(&dac, 0.5f);
    if (err != ESP_OK) return err;

    err = board_dac3100_set_mute(&dac, true);
    if (err != ESP_OK) return err;

    err = board_dac3100_set_mute(&dac, false);
    if (err != ESP_OK) return err;

    err = board_dac3100_set_output(&dac, BOARD_DAC3100_OUT_HEADPHONE);
    if (err != ESP_OK) return err;

    bool detected = false;
    err = board_dac3100_read_headset_detected(&dac, &detected);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "  DAC3100 control OK (headset_detected=%d)", (int)detected);

    return board_dac3100_set_output(&dac, BOARD_DAC3100_OUT_SPEAKER);
}

static esp_err_t check_mcp23017_u3(i2c_master_bus_handle_t bus)
{
    board_mcp23017_t u3 = {0};
    esp_err_t err = board_mcp23017_init(&u3, bus, BOARD_I2C_ADDR_MCP23017_U3, I2C_BRINGUP_FREQ_HZ);
    if (err != ESP_OK) return err;

    /* Configure mode contact pin & row pins as inputs with pull-ups */
    err = board_mcp23017_set_pin_dir(&u3, BOARD_U3_PIN_U5_CONTACT, true);
    if (err != ESP_OK) return err;
    err = board_mcp23017_set_pin_pullup(&u3, BOARD_U3_PIN_U5_CONTACT, true);
    if (err != ESP_OK) return err;

    err = board_mcp23017_set_pin_dir(&u3, BOARD_U3_PIN_ROW1, true);
    if (err != ESP_OK) return err;
    err = board_mcp23017_set_pin_pullup(&u3, BOARD_U3_PIN_ROW1, true);
    if (err != ESP_OK) return err;

    /* Configure mirrored IRQ on U3 and enable pin IRQ on mode contact + ROW1 */
    err = board_mcp23017_config_irq(&u3, true, false, false);
    if (err != ESP_OK) return err;
    err = board_mcp23017_set_pin_irq(&u3, BOARD_U3_PIN_U5_CONTACT, true);
    if (err != ESP_OK) return err;
    err = board_mcp23017_set_pin_irq(&u3, BOARD_U3_PIN_ROW1, true);
    if (err != ESP_OK) return err;

    /* Toggle U5 LED output pin and read back port states */
    err = board_mcp23017_set_pin_dir(&u3, BOARD_U3_PIN_U5_LED, false);
    if (err != ESP_OK) return err;
    err = board_mcp23017_write_pin(&u3, BOARD_U3_PIN_U5_LED, true);
    if (err != ESP_OK) return err;
    err = board_mcp23017_write_pin(&u3, BOARD_U3_PIN_U5_LED, false);
    if (err != ESP_OK) return err;

    uint8_t port_a = 0;
    uint8_t port_b = 0;
    uint8_t flags_a = 0;
    uint8_t cap_a = 0;

    err = board_mcp23017_read_port(&u3, MCP23017_PORT_A, &port_a);
    if (err != ESP_OK) return err;
    err = board_mcp23017_read_port(&u3, MCP23017_PORT_B, &port_b);
    if (err != ESP_OK) return err;
    err = board_mcp23017_read_int_flags(&u3, MCP23017_PORT_A, &flags_a);
    if (err != ESP_OK) return err;
    err = board_mcp23017_read_int_cap(&u3, MCP23017_PORT_A, &cap_a);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "  MCP23017 U3 (0x20) OK: PORTA=0x%02X PORTB=0x%02X INTFA=0x%02X INTCAPA=0x%02X",
             port_a, port_b, flags_a, cap_a);
    return ESP_OK;
}

static esp_err_t check_mcp23017_u6(i2c_master_bus_handle_t bus)
{
    board_mcp23017_t u6 = {0};
    esp_err_t err = board_mcp23017_init(&u6, bus, BOARD_I2C_ADDR_MCP23017_U6, I2C_BRINGUP_FREQ_HZ);
    if (err != ESP_OK) return err;

    /* Test LED matrix row/col outputs and backlight boost pin safely off at end */
    err = board_mcp23017_set_pin_dir(&u6, BOARD_U6_PIN_LED_ROW1, false);
    if (err != ESP_OK) return err;
    err = board_mcp23017_set_pin_dir(&u6, BOARD_U6_PIN_LED_COL1, false);
    if (err != ESP_OK) return err;
    err = board_mcp23017_set_pin_dir(&u6, BOARD_U6_PIN_BACKLIGHT_PWM, false);
    if (err != ESP_OK) return err;

    err = board_mcp23017_write_pin(&u6, BOARD_U6_PIN_LED_ROW1, true);
    if (err != ESP_OK) return err;
    err = board_mcp23017_write_pin(&u6, BOARD_U6_PIN_LED_COL1, true);
    if (err != ESP_OK) return err;

    err = board_mcp23017_write_pin(&u6, BOARD_U6_PIN_LED_ROW1, false);
    if (err != ESP_OK) return err;
    err = board_mcp23017_write_pin(&u6, BOARD_U6_PIN_LED_COL1, false);
    if (err != ESP_OK) return err;
    err = board_mcp23017_write_pin(&u6, BOARD_U6_PIN_BACKLIGHT_PWM, false);
    if (err != ESP_OK) return err;

    uint8_t port_a = 0;
    uint8_t port_b = 0;
    err = board_mcp23017_read_port(&u6, MCP23017_PORT_A, &port_a);
    if (err != ESP_OK) return err;
    err = board_mcp23017_read_port(&u6, MCP23017_PORT_B, &port_b);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "  MCP23017 U6 (0x21) OK: PORTA=0x%02X PORTB=0x%02X", port_a, port_b);
    return ESP_OK;
}

esp_err_t bringup_i2c_run(void)
{
    bringup_stats_t stats = {0};

    board_i2c_bus_config_t bus_cfg = {
        .port = I2C_BRINGUP_PORT,
        .sda_pin = (gpio_num_t)BOARD_PIN_I2C_SDA,
        .scl_pin = (gpio_num_t)BOARD_PIN_I2C_SCL,
        .clk_speed_hz = I2C_BRINGUP_FREQ_HZ,
        .enable_internal_pullup = true,
        .intr_priority = 0,
    };

    i2c_master_bus_handle_t bus = NULL;
    esp_err_t err = board_i2c_bus_init(&bus_cfg, &bus);
    record_check(&stats, "I2C master bus init", err);
    if (err != ESP_OK) {
        return err;
    }

    record_check(&stats, "I2C bus scan (0x18, 0x20, 0x21, 0x48)", check_bus_scan(bus));
    record_check(&stats, "ADS1115 single-shot read on AIN0", check_ads1115_ain0(bus));
    record_check(&stats, "DAC3100 init, gain, mute, output & jack status", check_dac3100_control(bus));
    record_check(&stats, "MCP23017 U3 (0x20) pin/pullup/IRQ/LED/port check", check_mcp23017_u3(bus));
    record_check(&stats, "MCP23017 U6 (0x21) LED/backlight/port check", check_mcp23017_u6(bus));

    esp_err_t deinit_err = board_i2c_bus_deinit(bus);
    record_check(&stats, "I2C master bus teardown", deinit_err);

    ESP_LOGI(TAG, "I2C bring-up summary: %d passed, %d failed", stats.passed, stats.failed);
    return (stats.failed == 0 && deinit_err == ESP_OK) ? ESP_OK : ESP_FAIL;
}
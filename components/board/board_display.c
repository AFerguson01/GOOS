#include "board_display.h"

#include <stdlib.h>
#include <string.h>
#include "esp_check.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "board_display";

/* Default 480x480 ST7701S RGB timing values (tune porch/PCLK during bring-up) */
#define DISP_DEFAULT_WIDTH          480u
#define DISP_DEFAULT_HEIGHT         480u
#define DISP_DEFAULT_PCLK_HZ        (12 * 1000 * 1000)

#define DISP_HSYNC_PULSE_WIDTH      4
#define DISP_HSYNC_BACK_PORCH       20
#define DISP_HSYNC_FRONT_PORCH      20

#define DISP_VSYNC_PULSE_WIDTH      4
#define DISP_VSYNC_BACK_PORCH       12
#define DISP_VSYNC_FRONT_PORCH      12

/* Helper: configure 3-wire SPI GPIOs (CS, SCK, SDA) for 9-bit command/data frames */
static esp_err_t disp_init_3wire_spi_gpios(const board_display_cfg_t *cfg)
{
    uint64_t pin_mask = (1ULL << cfg->spi_cs_gpio) |
                        (1ULL << cfg->spi_sck_gpio) |
                        (1ULL << cfg->spi_sda_gpio);

    gpio_config_t io_conf = {
        .pin_bit_mask = pin_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "3-wire SPI GPIO config failed");

    gpio_set_level(cfg->spi_cs_gpio, 1);
    gpio_set_level(cfg->spi_sck_gpio, 0);
    gpio_set_level(cfg->spi_sda_gpio, 0);
    return ESP_OK;
}

/* Helper: clock out a single 9-bit frame [D/C bit (MSB) + 8-bit byte] over 3-wire SPI */
static void st7701_bb_write_9bit(const board_display_cfg_t *cfg, bool is_data, uint8_t byte)
{
    uint16_t frame = (uint16_t)(((is_data ? 1u : 0u) << 8) | (uint16_t)byte);

    gpio_set_level(cfg->spi_cs_gpio, 0);
    esp_rom_delay_us(1);

    for (int bit = 8; bit >= 0; bit--) {
        gpio_set_level(cfg->spi_sck_gpio, 0);
        gpio_set_level(cfg->spi_sda_gpio, (frame >> bit) & 0x01u);
        esp_rom_delay_us(1);
        gpio_set_level(cfg->spi_sck_gpio, 1);
        esp_rom_delay_us(1);
    }

    gpio_set_level(cfg->spi_sck_gpio, 0);
    esp_rom_delay_us(1);
    gpio_set_level(cfg->spi_cs_gpio, 1);
    esp_rom_delay_us(1);
}

/* Helper: send a single command byte over 3-wire SPI */
static void st7701_write_cmd(const board_display_cfg_t *cfg, uint8_t cmd)
{
    st7701_bb_write_9bit(cfg, false, cmd);
}

/* Helper: send a command byte followed by parameter bytes over 3-wire SPI */
static void st7701_write_cmd_data(const board_display_cfg_t *cfg, uint8_t cmd, const uint8_t *data, size_t data_len)
{
    st7701_bb_write_9bit(cfg, false, cmd);
    for (size_t i = 0; i < data_len; i++) {
        st7701_bb_write_9bit(cfg, true, data[i]);
    }
}

/* Helper: run ST7701S initialization sequence over 3-wire SPI */
static void st7701_run_init_sequence(const board_display_cfg_t *cfg)
{
    /* Command2 Bank 0 (0x10): display timing, line/porch control, and gamma */
    st7701_write_cmd_data(cfg, 0xFF, (const uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x10}, 5);
    st7701_write_cmd_data(cfg, 0xC0, (const uint8_t[]){0x3B, 0x00}, 2);
    st7701_write_cmd_data(cfg, 0xC1, (const uint8_t[]){0x0D, 0x02}, 2);
    st7701_write_cmd_data(cfg, 0xC2, (const uint8_t[]){0x31, 0x05}, 2);
    st7701_write_cmd_data(cfg, 0xCD, (const uint8_t[]){0x08}, 1);

    /* Positive & negative gamma curves */
    st7701_write_cmd_data(cfg, 0xB0, (const uint8_t[]){
        0x00, 0x11, 0x18, 0x0E, 0x11, 0x06, 0x07, 0x08,
        0x07, 0x22, 0x04, 0x12, 0x0F, 0xAA, 0x31, 0x18
    }, 16);
    st7701_write_cmd_data(cfg, 0xB1, (const uint8_t[]){
        0x00, 0x11, 0x19, 0x0E, 0x12, 0x07, 0x08, 0x08,
        0x08, 0x22, 0x04, 0x11, 0x11, 0xA9, 0x32, 0x18
    }, 16);

    /* Command2 Bank 1 (0x11): power rails, VCOM, and GOA/GIP timing */
    st7701_write_cmd_data(cfg, 0xFF, (const uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x11}, 5);
    st7701_write_cmd_data(cfg, 0xB0, (const uint8_t[]){0x60}, 1);
    st7701_write_cmd_data(cfg, 0xB1, (const uint8_t[]){0x32}, 1);
    st7701_write_cmd_data(cfg, 0xB2, (const uint8_t[]){0x07}, 1);
    st7701_write_cmd_data(cfg, 0xB3, (const uint8_t[]){0x80}, 1);
    st7701_write_cmd_data(cfg, 0xB5, (const uint8_t[]){0x49}, 1);
    st7701_write_cmd_data(cfg, 0xB7, (const uint8_t[]){0x85}, 1);
    st7701_write_cmd_data(cfg, 0xB8, (const uint8_t[]){0x21}, 1);
    st7701_write_cmd_data(cfg, 0xC1, (const uint8_t[]){0x78}, 1);
    st7701_write_cmd_data(cfg, 0xC2, (const uint8_t[]){0x78}, 1);

    st7701_write_cmd_data(cfg, 0xE0, (const uint8_t[]){0x00, 0x1B, 0x02}, 3);
    st7701_write_cmd_data(cfg, 0xE1, (const uint8_t[]){
        0x08, 0xA0, 0x00, 0x00, 0x07, 0xA0, 0x00, 0x00,
        0x00, 0x44, 0x44
    }, 11);
    st7701_write_cmd_data(cfg, 0xE2, (const uint8_t[]){
        0x11, 0x11, 0x44, 0x44, 0xED, 0xA0, 0x00, 0x00,
        0xEC, 0xA0, 0x00, 0x00
    }, 12);
    st7701_write_cmd_data(cfg, 0xE3, (const uint8_t[]){0x00, 0x00, 0x11, 0x11}, 4);
    st7701_write_cmd_data(cfg, 0xE4, (const uint8_t[]){0x44, 0x44}, 2);
    st7701_write_cmd_data(cfg, 0xE5, (const uint8_t[]){
        0x0A, 0xE9, 0xD8, 0xA0, 0x0C, 0xEB, 0xD8, 0xA0,
        0x0E, 0xED, 0xD8, 0xA0, 0x10, 0xEF, 0xD8, 0xA0
    }, 16);
    st7701_write_cmd_data(cfg, 0xE6, (const uint8_t[]){0x00, 0x00, 0x11, 0x11}, 4);
    st7701_write_cmd_data(cfg, 0xE7, (const uint8_t[]){0x44, 0x44}, 2);
    st7701_write_cmd_data(cfg, 0xE8, (const uint8_t[]){
        0x09, 0xE8, 0xD8, 0xA0, 0x0B, 0xEA, 0xD8, 0xA0,
        0x0D, 0xEC, 0xD8, 0xA0, 0x0F, 0xEE, 0xD8, 0xA0
    }, 16);
    st7701_write_cmd_data(cfg, 0xEB, (const uint8_t[]){0x02, 0x00, 0xE4, 0xE4, 0x88, 0x00, 0x40}, 7);
    st7701_write_cmd_data(cfg, 0xEC, (const uint8_t[]){0x3C, 0x00}, 2);
    st7701_write_cmd_data(cfg, 0xED, (const uint8_t[]){
        0xAB, 0x89, 0x76, 0x54, 0x02, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0x20, 0x45, 0x67, 0x98, 0xBA
    }, 16);

    /* Memory access control (MADCTL) */
    st7701_write_cmd_data(cfg, 0x36, (const uint8_t[]){0x00}, 1);

    /* Command2 Bank 3 (0x13) */
    st7701_write_cmd_data(cfg, 0xFF, (const uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x13}, 5);
    st7701_write_cmd_data(cfg, 0xE5, (const uint8_t[]){0xE4}, 1);

    /* Return to Command1 (0x00) and set RGB565 pixel format */
    st7701_write_cmd_data(cfg, 0xFF, (const uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x00}, 5);
    st7701_write_cmd_data(cfg, 0x3A, (const uint8_t[]){0x50}, 1); /* 0x50 = RGB565 */

    st7701_write_cmd(cfg, 0x21); /* Display Inversion On */
    st7701_write_cmd(cfg, 0x11); /* Sleep Out */
    vTaskDelay(pdMS_TO_TICKS(100));

    st7701_write_cmd(cfg, 0x29); /* Display On */
    vTaskDelay(pdMS_TO_TICKS(50));
}

/* Helper: configure and create the 16-bit RGB panel handle */
static esp_err_t disp_init_rgb_panel(board_display_t *disp, const board_display_cfg_t *cfg)
{
    esp_lcd_rgb_panel_config_t rgb_cfg = {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .timings = {
            .pclk_hz = cfg->pclk_hz,
            .h_res = cfg->width,
            .v_res = cfg->height,
            .hsync_pulse_width = DISP_HSYNC_PULSE_WIDTH,
            .hsync_back_porch = DISP_HSYNC_BACK_PORCH,
            .hsync_front_porch = DISP_HSYNC_FRONT_PORCH,
            .vsync_pulse_width = DISP_VSYNC_PULSE_WIDTH,
            .vsync_back_porch = DISP_VSYNC_BACK_PORCH,
            .vsync_front_porch = DISP_VSYNC_FRONT_PORCH,
            .flags = {
                .pclk_active_neg = false,
            },
        },
        .data_width = 16,
        .num_fbs = 1,
        .bounce_buffer_size_px = cfg->width * 10,
        .hsync_gpio_num = cfg->hsync_gpio,
        .vsync_gpio_num = cfg->vsync_gpio,
        .de_gpio_num = cfg->de_gpio,
        .pclk_gpio_num = cfg->pclk_gpio,
        .disp_gpio_num = GPIO_NUM_NC,
        .flags = {
            .fb_in_psram = 1,
        },
    };

    memcpy(rgb_cfg.data_gpio_nums, cfg->data_gpios, sizeof(rgb_cfg.data_gpio_nums));

    ESP_RETURN_ON_ERROR(esp_lcd_new_rgb_panel(&rgb_cfg, &disp->panel),
                        TAG, "esp_lcd_new_rgb_panel failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(disp->panel), TAG, "panel reset failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(disp->panel), TAG, "panel init failed");

    return ESP_OK;
}

/* Helper: apply TPS61169 backlight enable/brightness state */
static esp_err_t disp_apply_backlight_hw(board_display_t *disp, bool enable, uint8_t brightness_pct)
{
    if (disp->bl_ctrl_gpio == GPIO_NUM_NC) {
        return ESP_OK;
    }

    if (brightness_pct > 100u) {
        brightness_pct = 100u;
    }

    int on_level = disp->bl_active_high ? 1 : 0;
    int off_level = disp->bl_active_high ? 0 : 1;

    if (!enable || brightness_pct == 0u) {
        gpio_set_level(disp->bl_ctrl_gpio, off_level);
        /* Hold low long enough to turn off TPS61169 reliably */
        vTaskDelay(pdMS_TO_TICKS(5));
        return ESP_OK;
    }

    /* Basic level control; TODO: replace with PWM or TPS61169 1-wire pulse train when adding dimming steps */
    gpio_set_level(disp->bl_ctrl_gpio, on_level);
    return ESP_OK;
}

esp_err_t board_display_init(board_display_t *disp, const board_display_cfg_t *cfg)
{
    if (disp == NULL || cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    board_display_cfg_t resolved = *cfg;
    if (resolved.width == 0u) {
        resolved.width = DISP_DEFAULT_WIDTH;
    }
    if (resolved.height == 0u) {
        resolved.height = DISP_DEFAULT_HEIGHT;
    }
    if (resolved.pclk_hz == 0u) {
        resolved.pclk_hz = DISP_DEFAULT_PCLK_HZ;
    }

    memset(disp, 0, sizeof(*disp));
    disp->width = resolved.width;
    disp->height = resolved.height;
    disp->bl_ctrl_gpio = resolved.bl_ctrl_gpio;
    disp->bl_active_high = resolved.bl_active_high;
    disp->brightness_pct = 80u;
    disp->bl_enabled = false;

    if (resolved.bl_ctrl_gpio != GPIO_NUM_NC) {
        gpio_config_t bl_io = {
            .pin_bit_mask = (1ULL << resolved.bl_ctrl_gpio),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&bl_io), TAG, "backlight GPIO config failed");
        gpio_set_level(resolved.bl_ctrl_gpio, resolved.bl_active_high ? 0 : 1);
    }

    if (resolved.rst_gpio != GPIO_NUM_NC) {
        gpio_config_t rst_io = {
            .pin_bit_mask = (1ULL << resolved.rst_gpio),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&rst_io), TAG, "reset GPIO config failed");
        gpio_set_level(resolved.rst_gpio, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(resolved.rst_gpio, 1);
        vTaskDelay(pdMS_TO_TICKS(120));
    }

    ESP_RETURN_ON_ERROR(disp_init_3wire_spi_gpios(&resolved),
                        TAG, "3-wire SPI GPIO init failed");
    st7701_run_init_sequence(&resolved);
    ESP_RETURN_ON_ERROR(disp_init_rgb_panel(disp, &resolved),
                        TAG, "RGB panel init failed");
    ESP_RETURN_ON_ERROR(board_display_set_backlight(disp, true, disp->brightness_pct),
                        TAG, "backlight enable failed");

    ESP_LOGI(TAG, "Display ready (%ux%u @ %lu Hz)",
             disp->width, disp->height, (unsigned long)resolved.pclk_hz);
    return ESP_OK;
}

esp_err_t board_display_set_backlight(board_display_t *disp, bool enable, uint8_t brightness_pct)
{
    if (disp == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (brightness_pct > 100u) {
        brightness_pct = 100u;
    }

    esp_err_t err = disp_apply_backlight_hw(disp, enable, brightness_pct);
    if (err == ESP_OK) {
        disp->bl_enabled = enable && (brightness_pct > 0u);
        disp->brightness_pct = brightness_pct;
    }
    return err;
}

esp_err_t board_display_draw_bitmap(board_display_t *disp,
                                    int x_start, int y_start,
                                    int x_end, int y_end,
                                    const void *color_data)
{
    if (disp == NULL || disp->panel == NULL || color_data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    return esp_lcd_panel_draw_bitmap(disp->panel, x_start, y_start, x_end, y_end, color_data);
}

esp_err_t board_display_fill_color(board_display_t *disp, uint16_t color565)
{
    if (disp == NULL || disp->panel == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t *line_buf = malloc((size_t)disp->width * sizeof(uint16_t));
    if (line_buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    for (uint16_t x = 0; x < disp->width; x++) {
        line_buf[x] = color565;
    }

    esp_err_t err = ESP_OK;
    for (uint16_t y = 0; y < disp->height; y++) {
        err = esp_lcd_panel_draw_bitmap(disp->panel, 0, y, disp->width, y + 1, line_buf);
        if (err != ESP_OK) {
            break;
        }
    }

    free(line_buf);
    return err;
}

esp_err_t board_display_deinit(board_display_t *disp)
{
    if (disp == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    board_display_set_backlight(disp, false, 0u);

    if (disp->panel != NULL) {
        esp_lcd_panel_del(disp->panel);
        disp->panel = NULL;
    }

    if (disp->io != NULL) {
        esp_lcd_panel_io_del(disp->io);
        disp->io = NULL;
    }

    return ESP_OK;
}
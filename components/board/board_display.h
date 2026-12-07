#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t width;                 /* Default: 480 */
    uint16_t height;                /* Default: 480 */
    uint32_t pclk_hz;               /* Default: ~12-16 MHz depending on PSRAM bandwidth */

    /* 3-wire SPI control bus (9-bit frames for ST7701S init) */
    gpio_num_t spi_cs_gpio;
    gpio_num_t spi_sck_gpio;
    gpio_num_t spi_sda_gpio;

    /* Optional hardware reset pin (GPIO_NUM_NC if tied to system reset) */
    gpio_num_t rst_gpio;

    /* RGB sync & clock pins */
    gpio_num_t pclk_gpio;
    gpio_num_t hsync_gpio;
    gpio_num_t vsync_gpio;
    gpio_num_t de_gpio;

    /* 16-bit RGB565 data lines: B0-B4, G0-G5, R0-R4; matching esp_lcd_rgb_panel_config_t */
    gpio_num_t data_gpios[16];

    /* TPS61169 backlight boost CTRL pin */
    gpio_num_t bl_ctrl_gpio;
    bool bl_active_high;            /* True when high enables TPS61169 */
} board_display_cfg_t;


typedef struct {
    esp_lcd_panel_io_handle_t io;       /* 3-wire SPI control IO handle */
    esp_lcd_panel_handle_t panel;       /* ST7701S / RGB panel handle */

    uint16_t width;
    uint16_t height;

    gpio_num_t bl_ctrl_gpio;
    bool bl_active_high;
    bool bl_enabled;
    uint8_t brightness_pct;             /* 0-100 */
} board_display_t;

esp_err_t board_display_init(board_display_t *disp, const board_display_cfg_t *cfg);
esp_err_t board_display_deinit(board_display_t *disp);

esp_err_t board_display_set_backlight(board_display_t *disp, bool enable, uint8_t brightness_pct);

esp_err_t board_display_draw_bitmap(board_display_t *disp, int x_start, int y_start, int x_end, int y_end, const void *color_data);

esp_err_t board_display_fill_color(board_display_t *disp, uint16_t color565);

#ifdef __cplusplus
}
#endif
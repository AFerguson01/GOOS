idf_component_register(
    SRCS 
        "board_ads1115.c"
        "board_dac3100.c"
        "board_display.c"
        "board_i2c.c"
        "board_mcp23017.c"
        "board_ws2812b.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES 
        esp_driver_i2c
        esp_driver_gpio
        esp_driver_rmt
        esp_lcd
        esp_timer
)

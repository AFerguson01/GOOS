idf_component_register(
    SRCS 
        "board_i2c.c"
        "board_mcp23017.c"
        "board_display.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES 
        esp_driver_i2c
        esp_driver_gpio
        esp_lcd
)

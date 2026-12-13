idf_component_register(
    SRCS 
        "bringup_ads1115.c" 
        "bringup_dac3100.c" 
        "bringup_ws2812b.c" 
        "bringup_display.c" 
        "bringup_i2c.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES 
        esp_driver_i2c
        board
)

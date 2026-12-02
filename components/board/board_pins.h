#pragma once

#include "driver/gpio.h"

/* 
    Shared I2C Bus
 */
#define BOARD_PIN_I2C_SDA               8u
#define BOARD_PIN_I2C_SCL               9u

// ---------------------------------------------------------------------------------------------------------------------

/* 
    WS2812B Smart LED Strip (12 LEDs C-B Piano Notes)
 */
#define BOARD_PIN_WS2812B_DATA          43u
#define BOARD_WS2812B_LED_COUNT         12u

// ---------------------------------------------------------------------------------------------------------------------

/* 
    ST7701S Display (40-Pin FPC) - 4" 480x480 TFT LCD
    Pins 1-3: LED_A, LED_K1, LED_K2 (backlight)
    Pin 5: VCI
    Pins 4,34,40: GND
    Pins 7-8: NC 
    Pins 16-33: DB0-DB17 (Blue 0-5, Green 6-11, Red 12-17)
*/
#define BOARD_PIN_LCD_SPI_SDA       10u /* Pin 9: 3-wire SPI data */
#define BOARD_PIN_LCD_SPI_SCK       11u /* Pin 10: 3-wire SPI clock */
#define BOARD_PIN_LCD_SPI_CS        12u /* Pin 11: 3-wire SPI chip select */

#define BOARD_PIN_LCD_PCLK          13u /* Pin 12: RGB dot clock */
#define BOARD_PIN_LCD_DE            14u /* Pin 13: RGB data enable */
#define BOARD_PIN_LCD_VSYNC         21u /* Pin 14: RGB vertical sync */
#define BOARD_PIN_LCD_HSYNC         47u /* Pin 15: RGB horizontal sync */

/* LCD_D0 = NC for 16-bit */
#define BOARD_PIN_LCD_D1            4u
#define BOARD_PIN_LCD_D2            45u
#define BOARD_PIN_LCD_D3            38u
#define BOARD_PIN_LCD_D4            39u
#define BOARD_PIN_LCD_D5            40u
#define BOARD_PIN_LCD_D6            41u
#define BOARD_PIN_LCD_D7            15u
#define BOARD_PIN_LCD_D8            16u
#define BOARD_PIN_LCD_D9            17u
#define BOARD_PIN_LCD_D10           18u
#define BOARD_PIN_LCD_D11           7u
/* LCD_D12 = NC for 16-bit */
#define BOARD_PIN_LCD_D13           42u
#define BOARD_PIN_LCD_D14           2u
#define BOARD_PIN_LCD_D15           3u
#define BOARD_PIN_LCD_D16           46u
#define BOARD_PIN_LCD_D17           1u

// ---------------------------------------------------------------------------------------------------------------------

/* 
    ADS1115 16-Bit I2C ADC
    Pins: VDD, GND, SCL, SDA, ADDR, ALRT, A0-A3
*/
#define BOARD_I2C_ADDR_ADS1115      0x48u
#define BOARD_ADS1115_CH_VOLUME     0u          /* AIN0 */

// ---------------------------------------------------------------------------------------------------------------------

/* 
    Adafruit TLV320DAC3100 I2S DAC
    Pins: VIN, GND, SCL, SDA, DIN, WSEL, BCK, MCLK, SPK-, SPK+, BIAS, AIN1, AIN2, IO, RST, HPR, HPL, MIC
    Default 7-bit I2C address: 0x18
*/
#define BOARD_I2C_ADDR_TLV320DAC3100    0x18u
#define BOARD_PIN_DAC_I2S_DIN           48u
#define BOARD_PIN_DAC_I2S_WSEL          6u
#define BOARD_PIN_DAC_I2S_BCK           5u

// ---------------------------------------------------------------------------------------------------------------------

/* 
    MCP23017 I2C GPIO Expanders
    U3 (0x20): Button matrix + U5_LED/U5_CONTACT (Mode Toggle Button), INTA Mirrored interrupt for both A and B side.
    U6 (0x21): LED matrix + U11_EN (Backlight Constant Boost Convertor), no interrupt required.
*/
#define BOARD_I2C_ADDR_MCP23017_U3      0x20u
#define BOARD_I2C_ADDR_MCP23017_U6      0x21u

#define BOARD_PIN_MCP23017_U3_INTA      44u /* U3 INTA (mirrored A+B) */

/* ----- U3 (0x20) expander pins ----- */
#define BOARD_U3_PIN_COL9               0u          /* GPA0 (pin 21) */
#define BOARD_U3_PIN_ROW1               1u          /* GPA1 (pin 22) */
#define BOARD_U3_PIN_ROW2               2u          /* GPA2 (pin 23) */
#define BOARD_U3_PIN_ROW3               3u          /* GPA3 (pin 24) */
#define BOARD_U3_PIN_ROW4               4u          /* GPA4 (pin 25) */
/* GPA5 (pin 26) = NC */
#define BOARD_U3_PIN_U5_CONTACT         6u          /* GPA6 (pin 27) */
#define BOARD_U3_PIN_U5_LED             7u          /* GPA7 (pin 28) */

#define BOARD_U3_PIN_COL1               8u          /* GPB0 (pin 1) */
#define BOARD_U3_PIN_COL2               9u          /* GPB1 (pin 2) */
#define BOARD_U3_PIN_COL3               10u         /* GPB2 (pin 3) */
#define BOARD_U3_PIN_COL4               11u         /* GPB3 (pin 4) */
#define BOARD_U3_PIN_COL5               12u         /* GPB4 (pin 5) */
#define BOARD_U3_PIN_COL6               13u         /* GPB5 (pin 6) */
#define BOARD_U3_PIN_COL7               14u         /* GPB6 (pin 7) */
#define BOARD_U3_PIN_COL8               15u         /* GPB7 (pin 8) */

/* ----- U6 (0x21) expander pins ----- */
#define BOARD_U6_PIN_LED_COL9           0u          /* GPA0 (pin 21) */
#define BOARD_U6_PIN_LED_ROW1           1u          /* GPA1 (pin 22) */
#define BOARD_U6_PIN_LED_ROW2           2u          /* GPA2 (pin 23) */
/* GPA3-GPA6 (pins 24-27) = NC */
#define BOARD_U6_PIN_BACKLIGHT_PWM      7u          /* GPA7 (pin 28): backlight boost enable */

#define BOARD_U6_PIN_LED_COL1           8u          /* GPB0 (pin 1) */
#define BOARD_U6_PIN_LED_COL2           9u          /* GPB1 (pin 2) */
#define BOARD_U6_PIN_LED_COL3           10u         /* GPB2 (pin 3) */
#define BOARD_U6_PIN_LED_COL4           11u         /* GPB3 (pin 4) */
#define BOARD_U6_PIN_LED_COL5           12u         /* GPB4 (pin 5) */
#define BOARD_U6_PIN_LED_COL6           13u         /* GPB5 (pin 6) */
#define BOARD_U6_PIN_LED_COL7           14u         /* GPB6 (pin 7) */
#define BOARD_U6_PIN_LED_COL8           15u         /* GPB7 (pin 8) */
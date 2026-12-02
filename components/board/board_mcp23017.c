#include "board_mcp23017.h"
#include "board_i2c.h"
#include "esp_log.h"

static const char *TAG = "board_mcp23017";

/* MCP23017 register addresses (IOCON.BANK = 0) */
#define MCP23017_REG_IODIRA    0x00u
#define MCP23017_REG_IODIRB    0x01u
#define MCP23017_REG_GPINTENA  0x04u
#define MCP23017_REG_GPINTENB  0x05u
#define MCP23017_REG_DEFVALA   0x06u
#define MCP23017_REG_DEFVALB   0x07u
#define MCP23017_REG_INTCONA   0x08u
#define MCP23017_REG_INTCONB   0x09u
#define MCP23017_REG_IOCON     0x0Au
#define MCP23017_REG_GPPUA     0x0Cu
#define MCP23017_REG_GPPUB     0x0Du
#define MCP23017_REG_INTFA     0x0Eu
#define MCP23017_REG_INTFB     0x0Fu
#define MCP23017_REG_INTCAPA   0x10u
#define MCP23017_REG_INTCAPB   0x11u
#define MCP23017_REG_GPIOA     0x12u
#define MCP23017_REG_GPIOB     0x13u
#define MCP23017_REG_OLATA     0x14u
#define MCP23017_REG_OLATB     0x15u

/* IOCON bit masks (BANK = 0) */
#define MCP23017_IOCON_INTPOL  (1u << 1)
#define MCP23017_IOCON_ODR     (1u << 2)
#define MCP23017_IOCON_MIRROR  (1u << 6)

#define MCP23017_I2C_TIMEOUT_MS 50

static esp_err_t mcp_write_reg(const board_mcp23017_t *chip, uint8_t reg, uint8_t val)
{
    if (chip == NULL || chip->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(chip->dev, buf, sizeof(buf), MCP23017_I2C_TIMEOUT_MS);
}

static esp_err_t mcp_read_reg(const board_mcp23017_t *chip, uint8_t reg, uint8_t *out_val)
{
    if (chip == NULL || chip->dev == NULL || out_val == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return i2c_master_transmit_receive(chip->dev,
                                       &reg,
                                       1,
                                       out_val,
                                       1,
                                       MCP23017_I2C_TIMEOUT_MS);
}

static esp_err_t mcp_port_regs(uint8_t port, uint8_t base_a, uint8_t base_b, uint8_t *out_reg)
{
    if (out_reg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (port == 0) {
        *out_reg = base_a;
        return ESP_OK;
    }
    if (port == 1) {
        *out_reg = base_b;
        return ESP_OK;
    }
    return ESP_ERR_INVALID_ARG;
}

static esp_err_t mcp_pin_to_reg_bit(uint8_t pin, uint8_t base_a, uint8_t base_b,
                                    uint8_t *out_reg, uint8_t *out_bit)
{
    if (pin >= 16 || out_reg == NULL || out_bit == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t port = (pin < 8) ? 0 : 1;
    *out_bit = (uint8_t)(pin % 8);
    return mcp_port_regs(port, base_a, base_b, out_reg);
}

esp_err_t board_mcp23017_init(board_mcp23017_t *chip,
                               i2c_master_bus_handle_t bus,
                               uint8_t addr_7bit,
                               uint32_t scl_speed_hz)
{
    if (chip == NULL || bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    chip->addr_7bit = addr_7bit;
    chip->dev = NULL;

    esp_err_t err = board_i2c_add_device(bus, addr_7bit, scl_speed_hz, &chip->dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add MCP23017 at 0x%02X: %s", addr_7bit, esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "MCP23017 ready at 0x%02X", addr_7bit);
    return ESP_OK;
}

esp_err_t board_mcp23017_set_pin_dir(board_mcp23017_t *chip, uint8_t pin, bool is_input)
{
    uint8_t reg = 0, bit = 0, val = 0;
    esp_err_t err = mcp_pin_to_reg_bit(pin, MCP23017_REG_IODIRA, MCP23017_REG_IODIRB, &reg, &bit);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp_read_reg(chip, reg, &val);
    if (err != ESP_OK) {
        return err;
    }

    if (is_input) {
        val |= (uint8_t)(1u << bit);
    } else {
        val &= (uint8_t)~(1u << bit);
    }

    return mcp_write_reg(chip, reg, val);
}

esp_err_t board_mcp23017_set_pin_pullup(board_mcp23017_t *chip, uint8_t pin, bool enable_pullup)
{
    uint8_t reg = 0, bit = 0, val = 0;
    esp_err_t err = mcp_pin_to_reg_bit(pin, MCP23017_REG_GPPUA, MCP23017_REG_GPPUB, &reg, &bit);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp_read_reg(chip, reg, &val);
    if (err != ESP_OK) {
        return err;
    }

    if (enable_pullup) {
        val |= (uint8_t)(1u << bit);
    } else {
        val &= (uint8_t)~(1u << bit);
    }

    return mcp_write_reg(chip, reg, val);
}

esp_err_t board_mcp23017_write_pin(board_mcp23017_t *chip, uint8_t pin, bool high)
{
    uint8_t reg = 0, bit = 0, val = 0;
    esp_err_t err = mcp_pin_to_reg_bit(pin, MCP23017_REG_OLATA, MCP23017_REG_OLATB, &reg, &bit);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp_read_reg(chip, reg, &val);
    if (err != ESP_OK) {
        return err;
    }

    if (high) {
        val |= (uint8_t)(1u << bit);
    } else {
        val &= (uint8_t)~(1u << bit);
    }

    return mcp_write_reg(chip, reg, val);
}

esp_err_t board_mcp23017_read_pin(board_mcp23017_t *chip, uint8_t pin, bool *out_high)
{
    if (out_high == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t reg = 0, bit = 0, val = 0;
    esp_err_t err = mcp_pin_to_reg_bit(pin, MCP23017_REG_GPIOA, MCP23017_REG_GPIOB, &reg, &bit);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp_read_reg(chip, reg, &val);
    if (err != ESP_OK) {
        return err;
    }

    *out_high = ((val & (uint8_t)(1u << bit)) != 0);
    return ESP_OK;
}

esp_err_t board_mcp23017_write_port(board_mcp23017_t *chip, uint8_t port, uint8_t value)
{
    uint8_t reg = 0;
    esp_err_t err = mcp_port_regs(port, MCP23017_REG_OLATA, MCP23017_REG_OLATB, &reg);
    if (err != ESP_OK) {
        return err;
    }
    return mcp_write_reg(chip, reg, value);
}

esp_err_t board_mcp23017_read_port(board_mcp23017_t *chip, uint8_t port, uint8_t *out_value)
{
    if (out_value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t reg = 0;
    esp_err_t err = mcp_port_regs(port, MCP23017_REG_GPIOA, MCP23017_REG_GPIOB, &reg);
    if (err != ESP_OK) {
        return err;
    }
    return mcp_read_reg(chip, reg, out_value);
}

esp_err_t board_mcp23017_config_irq(board_mcp23017_t *chip,
                                    bool mirror,
                                    bool open_drain,
                                    bool active_high)
{
    uint8_t val = 0;
    esp_err_t err = mcp_read_reg(chip, MCP23017_REG_IOCON, &val);
    if (err != ESP_OK) {
        return err;
    }

    if (mirror) {
        val |= (uint8_t)MCP23017_IOCON_MIRROR;
    } else {
        val &= (uint8_t)~MCP23017_IOCON_MIRROR;
    }

    if (open_drain) {
        val |= (uint8_t)MCP23017_IOCON_ODR;
    } else {
        val &= (uint8_t)~MCP23017_IOCON_ODR;
    }

    if (active_high) {
        val |= (uint8_t)MCP23017_IOCON_INTPOL;
    } else {
        val &= (uint8_t)~MCP23017_IOCON_INTPOL;
    }

    return mcp_write_reg(chip, MCP23017_REG_IOCON, val);
}

esp_err_t board_mcp23017_set_pin_irq(board_mcp23017_t *chip, uint8_t pin, bool enable)
{
    uint8_t reg = 0, bit = 0, val = 0;
    esp_err_t err = mcp_pin_to_reg_bit(pin, MCP23017_REG_GPINTENA, MCP23017_REG_GPINTENB, &reg, &bit);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp_read_reg(chip, reg, &val);
    if (err != ESP_OK) {
        return err;
    }

    if (enable) {
        val |= (uint8_t)(1u << bit);
    } else {
        val &= (uint8_t)~(1u << bit);
    }

    return mcp_write_reg(chip, reg, val);
}

esp_err_t board_mcp23017_set_pin_irq_mode(board_mcp23017_t *chip,
                                        uint8_t pin,
                                        bool compare_to_defval,
                                        bool defval_high)
{
    uint8_t reg = 0, bit = 0, val = 0;

    esp_err_t err = mcp_pin_to_reg_bit(pin, MCP23017_REG_INTCONA, MCP23017_REG_INTCONB, &reg, &bit);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp_read_reg(chip, reg, &val);
    if (err != ESP_OK) {
        return err;
    }

    if (compare_to_defval) {
        val |= (uint8_t)(1u << bit);
    } else {
        val &= (uint8_t)~(1u << bit);
    }

    err = mcp_write_reg(chip, reg, val);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp_pin_to_reg_bit(pin, MCP23017_REG_DEFVALA, MCP23017_REG_DEFVALB, &reg, &bit);
    if (err != ESP_OK) {
        return err;
    }

    err = mcp_read_reg(chip, reg, &val);
    if (err != ESP_OK) {
        return err;
    }

    if (defval_high) {
        val |= (uint8_t)(1u << bit);
    } else {
        val &= (uint8_t)~(1u << bit);
    }

    return mcp_write_reg(chip, reg, val);
}

esp_err_t board_mcp23017_read_int_flags(board_mcp23017_t *chip, uint8_t port, uint8_t *out_flags)
{
    if (out_flags == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t reg = 0;
    esp_err_t err = mcp_port_regs(port, MCP23017_REG_INTFA, MCP23017_REG_INTFB, &reg);
    if (err != ESP_OK) {
        return err;
    }
    return mcp_read_reg(chip, reg, out_flags);
}

esp_err_t board_mcp23017_read_int_cap(board_mcp23017_t *chip, uint8_t port, uint8_t *out_cap)
{
    if (out_cap == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t reg = 0;
    esp_err_t err = mcp_port_regs(port, MCP23017_REG_INTCAPA, MCP23017_REG_INTCAPB, &reg);
    if (err != ESP_OK) {
        return err;
    }
    return mcp_read_reg(chip, reg, out_cap);
}
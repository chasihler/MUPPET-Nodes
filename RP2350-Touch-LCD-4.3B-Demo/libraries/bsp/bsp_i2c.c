#include "bsp_i2c.h"

#include "hardware/i2c.h"


void bsp_i2c_write(uint8_t device_addr, uint8_t *buffer, size_t len)
{
    i2c_write_blocking(BSP_I2C_NUM, device_addr, buffer, len, false);
}


void bsp_i2c_write_reg8(uint8_t device_addr, uint8_t reg_addr, uint8_t *buffer, size_t len)
{
    uint8_t write_buffer[len + 1];
    write_buffer[0] = reg_addr;
    memcpy(write_buffer + 1, buffer, len);
    i2c_write_blocking(BSP_I2C_NUM, device_addr, write_buffer, len + 1, false);
}

void bsp_i2c_read_reg8(uint8_t device_addr, uint8_t reg_addr, uint8_t *buffer, size_t len)
{
    i2c_write_blocking(BSP_I2C_NUM, device_addr, &reg_addr, 1, true);
    i2c_read_blocking(BSP_I2C_NUM, device_addr, buffer, len, false);
}

void bsp_i2c_write_reg16(uint8_t device_addr, uint16_t reg_addr, uint8_t *buffer, size_t len)
{
    bsp_i2c_write_reg16_timeout(device_addr, reg_addr, buffer, len, 20000);
}

int bsp_i2c_write_reg16_timeout(uint8_t device_addr, uint16_t reg_addr, uint8_t *buffer, size_t len, uint32_t timeout_us)
{
    uint8_t write_buffer[len + 2];
    write_buffer[0] = (uint8_t)(reg_addr >> 8);
    write_buffer[1] = (uint8_t)(reg_addr);
    memcpy(write_buffer + 2, buffer, len);
    return i2c_write_timeout_us(BSP_I2C_NUM, device_addr, write_buffer, len + 2, false, timeout_us);
}


void bsp_i2c_read_reg16(uint8_t device_addr, uint16_t reg_addr, uint8_t *buffer, size_t len)
{
    bsp_i2c_read_reg16_timeout(device_addr, reg_addr, buffer, len, 20000);
}

int bsp_i2c_read_reg16_timeout(uint8_t device_addr, uint16_t reg_addr, uint8_t *buffer, size_t len, uint32_t timeout_us)
{
    uint8_t write_buffer[2];
    write_buffer[0] = (uint8_t)(reg_addr >> 8);
    write_buffer[1] = (uint8_t)(reg_addr);
    int written = i2c_write_timeout_us(BSP_I2C_NUM, device_addr, write_buffer, 2, true, timeout_us);
    if (written != 2)
    {
        return written;
    }
    return i2c_read_timeout_us(BSP_I2C_NUM, device_addr, buffer, len, false, timeout_us);
}

void bsp_i2c_init(void)
{
    i2c_init(BSP_I2C_NUM, 400 * 1000);
    gpio_set_function(BSP_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(BSP_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(BSP_I2C_SDA_PIN);
    gpio_pull_up(BSP_I2C_SCL_PIN);
}
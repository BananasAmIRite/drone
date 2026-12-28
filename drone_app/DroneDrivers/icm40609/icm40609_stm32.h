#ifndef _ICM40609_STM32_H_
#define _ICM40609_STM32_H_

/* I2C access for the ICM-40609-D. Include from icm40609_drv.cpp only. */

#include "icm40609_defs.h"

#include "stm32h7xx_hal.h"
#include "stdint.h"

#define ICM40609_I2C_TIMEOUT_MS 10

static I2C_HandleTypeDef *_icm40609_i2c_port;

static void icm40609_assignI2C(I2C_HandleTypeDef *hi2c_device) {
    _icm40609_i2c_port = hi2c_device;
}

static int8_t icm40609_read(uint8_t reg_addr, uint8_t *data, uint32_t len) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(_icm40609_i2c_port, ICM40609_I2C_ADDR << 1,
                                                reg_addr, I2C_MEMADD_SIZE_8BIT,
                                                data, len, ICM40609_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? 0 : 1;
}

static int8_t icm40609_write(uint8_t reg_addr, const uint8_t *data, uint32_t len) {
    // the HAL takes a non-const pointer but does not modify the data
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(_icm40609_i2c_port, ICM40609_I2C_ADDR << 1,
                                                 reg_addr, I2C_MEMADD_SIZE_8BIT,
                                                 (uint8_t *)data, len, ICM40609_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? 0 : 1;
}

static void icm40609_delay_ms(uint32_t ms) {
    HAL_Delay(ms);
}

#endif

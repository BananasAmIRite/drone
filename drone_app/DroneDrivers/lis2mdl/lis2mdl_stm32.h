#ifndef _LIS2MDL_STM32_H_
#define _LIS2MDL_STM32_H_

/* I2C access for the LIS2MDL. Include from lis2mdl_drv.cpp only. */

#include "lis2mdl_reg.h"

#include "stm32h7xx_hal.h"

#define LIS2MDL_I2C_TIMEOUT_MS 10

/* The top bit of the register address turns on auto-increment for multi-byte transfers */
#define LIS2MDL_AUTO_INCREMENT 0x80

/* LIS2MDL_I2C_ADD from ST is the 8-bit read address; the HAL sets the read/write bit itself */
#define LIS2MDL_HAL_ADDR (LIS2MDL_I2C_ADD & 0xFE)

static int32_t lis2mdl_read(void *handle, uint8_t reg_addr, uint8_t *data, uint16_t len) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read((I2C_HandleTypeDef *)handle, LIS2MDL_HAL_ADDR,
                                                reg_addr | LIS2MDL_AUTO_INCREMENT,
                                                I2C_MEMADD_SIZE_8BIT,
                                                data, len, LIS2MDL_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? 0 : -1;
}

static int32_t lis2mdl_write(void *handle, uint8_t reg_addr, const uint8_t *data, uint16_t len) {
    // the HAL takes a non-const pointer but does not modify the data
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write((I2C_HandleTypeDef *)handle, LIS2MDL_HAL_ADDR,
                                                 reg_addr | LIS2MDL_AUTO_INCREMENT,
                                                 I2C_MEMADD_SIZE_8BIT,
                                                 (uint8_t *)data, len, LIS2MDL_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? 0 : -1;
}

static void lis2mdl_delay_ms(uint32_t ms) {
    HAL_Delay(ms);
}

#endif

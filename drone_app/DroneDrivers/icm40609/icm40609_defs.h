/****************************************************************************
** Copyright (C) 2026 MikroElektronika d.o.o.
** Contact: https://www.mikroe.com/contact
**
** Permission is hereby granted, free of charge, to any person obtaining a copy
** of this software and associated documentation files (the "Software"), to deal
** in the Software without restriction, including without limitation the rights
** to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
** copies of the Software, and to permit persons to whom the Software is
** furnished to do so, subject to the following conditions:
** The above copyright notice and this permission notice shall be
** included in all copies or substantial portions of the Software.
**
** THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
** EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
** OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
** IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
** DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT
** OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE
**  USE OR OTHER DEALINGS IN THE SOFTWARE.
****************************************************************************/

/*
 * ICM-40609-D registers, settings and types.
 *
 * Reduced from MikroElektronika's "6DOF IMU 24 Click" driver (c6dofimu24):
 * I2C only, optional data-ready interrupt, no FIFO.
 */

#ifndef _ICM40609_DEFS_H_
#define _ICM40609_DEFS_H_

#include <stdint.h>

/* Return codes */
#define ICM40609_OK                   INT8_C(0)
#define ICM40609_E_COM_FAIL           INT8_C(-1)
#define ICM40609_E_DEV_NOT_FOUND      INT8_C(-2)
#define ICM40609_E_RESET              INT8_C(-3)

/* I2C address, set by the AD0 pin (JP2 on the sensor board) */
#define ICM40609_I2C_ADDR_AD0_LOW     UINT8_C(0x68)
#define ICM40609_I2C_ADDR_AD0_HIGH    UINT8_C(0x69)
#define ICM40609_I2C_ADDR             ICM40609_I2C_ADDR_AD0_HIGH

/* Registers (user bank 0) */
#define ICM40609_REG_DEVICE_CONFIG    UINT8_C(0x11)
#define ICM40609_REG_INT_CONFIG       UINT8_C(0x14)
#define ICM40609_REG_TEMP_DATA1       UINT8_C(0x1D) /* temp, accel xyz, gyro xyz: 14 bytes */
#define ICM40609_REG_INT_STATUS       UINT8_C(0x2D)
#define ICM40609_REG_PWR_MGMT0        UINT8_C(0x4E)
#define ICM40609_REG_GYRO_CONFIG0     UINT8_C(0x4F)
#define ICM40609_REG_ACCEL_CONFIG0    UINT8_C(0x50)
#define ICM40609_REG_INT_CONFIG1      UINT8_C(0x64)
#define ICM40609_REG_INT_SOURCE0      UINT8_C(0x65)
#define ICM40609_REG_WHO_AM_I         UINT8_C(0x75)

#define ICM40609_CHIP_ID              UINT8_C(0x3B)
#define ICM40609_SOFT_RESET           UINT8_C(0x01)
#define ICM40609_RESET_DONE           UINT8_C(0x10)
#define ICM40609_ACCEL_GYRO_LOW_NOISE UINT8_C(0x0F)

#define ICM40609_INT1_PULSE_PP_HIGH   UINT8_C(0x03) /* pulsed, push-pull, active high */
#define ICM40609_INT_ASYNC_RESET      UINT8_C(0x10) /* must be cleared for INT1 to work */
#define ICM40609_DATA_READY_INT1      UINT8_C(0x08)

#define ICM40609_TEMP_LSB_PER_C       132.48f
#define ICM40609_TEMP_OFFSET_C        25.0f

/* Full-scale ranges. Each step halves the range. */
enum icm40609_accel_range {
    ICM40609_ACCEL_32G = 0,
    ICM40609_ACCEL_16G = 1,
    ICM40609_ACCEL_8G  = 2,
    ICM40609_ACCEL_4G  = 3
};

enum icm40609_gyro_range {
    ICM40609_GYRO_2000DPS = 0,
    ICM40609_GYRO_1000DPS = 1,
    ICM40609_GYRO_500DPS  = 2,
    ICM40609_GYRO_250DPS  = 3,
    ICM40609_GYRO_125DPS  = 4
};

/* Output data rate, shared by accel and gyro */
enum icm40609_odr {
    ICM40609_ODR_8000HZ = 0x03,
    ICM40609_ODR_4000HZ = 0x04,
    ICM40609_ODR_2000HZ = 0x05,
    ICM40609_ODR_1000HZ = 0x06,
    ICM40609_ODR_200HZ  = 0x07,
    ICM40609_ODR_100HZ  = 0x08,
    ICM40609_ODR_50HZ   = 0x09,
    ICM40609_ODR_500HZ  = 0x0F
};

struct icm40609_config {
    enum icm40609_accel_range accel_range;
    enum icm40609_gyro_range gyro_range;
    enum icm40609_odr odr;
    uint8_t use_interrupt; /* 1: pulse INT1 high when new data is ready, 0: off */
};

struct icm40609_axes {
    float x;
    float y;
    float z;
};

struct icm40609_sensor_data {
    struct icm40609_axes accel; /* g */
    struct icm40609_axes gyro;  /* deg/s */
    float temperature;          /* deg C */
};

/* Bus functions return 0 on success */
typedef int8_t (*icm40609_read_fptr_t)(uint8_t reg_addr, uint8_t *data, uint32_t len);
typedef int8_t (*icm40609_write_fptr_t)(uint8_t reg_addr, const uint8_t *data, uint32_t len);
typedef void (*icm40609_delay_ms_fptr_t)(uint32_t ms);

struct icm40609_dev {
    icm40609_read_fptr_t read;
    icm40609_write_fptr_t write;
    icm40609_delay_ms_fptr_t delay_ms;
    float accel_lsb_per_g;  /* set by icm40609_set_config() */
    float gyro_lsb_per_dps; /* set by icm40609_set_config() */
};

#endif

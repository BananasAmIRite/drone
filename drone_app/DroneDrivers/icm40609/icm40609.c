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

/* Reduced from MikroElektronika's "6DOF IMU 24 Click" driver (c6dofimu24). */

#include "icm40609.h"

static int8_t write_reg(uint8_t reg, uint8_t value, struct icm40609_dev *dev)
{
    return (dev->write(reg, &value, 1) == 0) ? ICM40609_OK : ICM40609_E_COM_FAIL;
}

static int8_t read_regs(uint8_t reg, uint8_t *data, uint32_t len, struct icm40609_dev *dev)
{
    return (dev->read(reg, data, len) == 0) ? ICM40609_OK : ICM40609_E_COM_FAIL;
}

/* Sensor data is big-endian */
static float to_float(const uint8_t *data)
{
    return (float)(int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

int8_t icm40609_init(struct icm40609_dev *dev)
{
    uint8_t value = 0;
    int8_t rslt;

    rslt = read_regs(ICM40609_REG_WHO_AM_I, &value, 1, dev);
    if (rslt != ICM40609_OK) return rslt;
    if (value != ICM40609_CHIP_ID) return ICM40609_E_DEV_NOT_FOUND;

    rslt = write_reg(ICM40609_REG_DEVICE_CONFIG, ICM40609_SOFT_RESET, dev);
    if (rslt != ICM40609_OK) return rslt;
    dev->delay_ms(10);

    rslt = read_regs(ICM40609_REG_INT_STATUS, &value, 1, dev);
    if (rslt != ICM40609_OK) return rslt;

    return (value & ICM40609_RESET_DONE) ? ICM40609_OK : ICM40609_E_RESET;
}

static int8_t set_interrupt(uint8_t enable, struct icm40609_dev *dev)
{
    uint8_t value = 0;
    int8_t rslt;

    if (!enable) return write_reg(ICM40609_REG_INT_SOURCE0, 0, dev);

    rslt = write_reg(ICM40609_REG_INT_CONFIG, ICM40609_INT1_PULSE_PP_HIGH, dev);
    if (rslt != ICM40609_OK) return rslt;

    rslt = read_regs(ICM40609_REG_INT_CONFIG1, &value, 1, dev);
    if (rslt != ICM40609_OK) return rslt;

    rslt = write_reg(ICM40609_REG_INT_CONFIG1, (uint8_t)(value & ~ICM40609_INT_ASYNC_RESET), dev);
    if (rslt != ICM40609_OK) return rslt;

    return write_reg(ICM40609_REG_INT_SOURCE0, ICM40609_DATA_READY_INT1, dev);
}

int8_t icm40609_set_config(const struct icm40609_config *config, struct icm40609_dev *dev)
{
    int8_t rslt;

    rslt = write_reg(ICM40609_REG_GYRO_CONFIG0,
                     (uint8_t)((config->gyro_range << 5) | config->odr), dev);
    if (rslt != ICM40609_OK) return rslt;

    rslt = write_reg(ICM40609_REG_ACCEL_CONFIG0,
                     (uint8_t)((config->accel_range << 5) | config->odr), dev);
    if (rslt != ICM40609_OK) return rslt;

    dev->gyro_lsb_per_dps = 32768.0f / 2000.0f * (float)(1 << config->gyro_range);
    dev->accel_lsb_per_g = 32768.0f / 32.0f * (float)(1 << config->accel_range);

    rslt = set_interrupt(config->use_interrupt, dev);
    if (rslt != ICM40609_OK) return rslt;

    rslt = write_reg(ICM40609_REG_PWR_MGMT0, ICM40609_ACCEL_GYRO_LOW_NOISE, dev);
    if (rslt != ICM40609_OK) return rslt;

    dev->delay_ms(100); /* gyro start-up */

    return ICM40609_OK;
}

int8_t icm40609_get_sensor_data(struct icm40609_sensor_data *data, struct icm40609_dev *dev)
{
    uint8_t buf[14];
    int8_t rslt = read_regs(ICM40609_REG_TEMP_DATA1, buf, sizeof(buf), dev);
    if (rslt != ICM40609_OK) return rslt;

    data->temperature = to_float(&buf[0]) / ICM40609_TEMP_LSB_PER_C + ICM40609_TEMP_OFFSET_C;

    data->accel.x = to_float(&buf[2]) / dev->accel_lsb_per_g;
    data->accel.y = to_float(&buf[4]) / dev->accel_lsb_per_g;
    data->accel.z = to_float(&buf[6]) / dev->accel_lsb_per_g;

    data->gyro.x = to_float(&buf[8]) / dev->gyro_lsb_per_dps;
    data->gyro.y = to_float(&buf[10]) / dev->gyro_lsb_per_dps;
    data->gyro.z = to_float(&buf[12]) / dev->gyro_lsb_per_dps;

    return ICM40609_OK;
}

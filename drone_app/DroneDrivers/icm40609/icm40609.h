#ifndef _ICM40609_H_
#define _ICM40609_H_

#include "icm40609_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* All functions return ICM40609_OK (0) or a negative ICM40609_E_* code. */

/* Resets the sensor and checks its chip ID. Set read, write and delay_ms first. */
int8_t icm40609_init(struct icm40609_dev *dev);

/* Applies ranges, data rate and interrupt choice, then turns on the accel and gyro. Blocks for 100 ms. */
int8_t icm40609_set_config(const struct icm40609_config *config, struct icm40609_dev *dev);

/* Reads accel, gyro and temperature in one transfer. */
int8_t icm40609_get_sensor_data(struct icm40609_sensor_data *data, struct icm40609_dev *dev);

#ifdef __cplusplus
}
#endif

#endif

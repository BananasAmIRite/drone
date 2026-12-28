#include "icm40609.h"
#include "icm40609_stm32.h"
#include "drone_io.hpp"

// Defined in Core/Src/main.c
extern I2C_HandleTypeDef hi2c1;

static icm40609_dev icm_io;

static icm40609_config icm_config = {
    ICM40609_ACCEL_16G,
    ICM40609_GYRO_2000DPS,
    ICM40609_ODR_1000HZ,
    0 // use_interrupt, set by imu_init()
};

static volatile bool icm_data_ready = false;

int8_t DroneIO::imu_init(bool use_interrupt) {
    icm_config.use_interrupt = use_interrupt;
    icm_data_ready = false;

    icm40609_assignI2C(&hi2c1);
    icm_io.read = icm40609_read;
    icm_io.write = icm40609_write;
    icm_io.delay_ms = icm40609_delay_ms;

    int8_t status = icm40609_init(&icm_io);
    if (status != ICM40609_OK) return status;

    return icm40609_set_config(&icm_config, &icm_io);
}

void DroneIO::imu_on_interrupt() {
    icm_data_ready = true;
}

bool DroneIO::imu_data_ready() {
    if (!icm_config.use_interrupt) return true;
    if (!icm_data_ready) return false;
    icm_data_ready = false;
    return true;
}

int8_t DroneIO::imu_read(ImuReadings& readings) {
    icm40609_sensor_data data;
    int8_t status = icm40609_get_sensor_data(&data, &icm_io);

    readings.available = (status == ICM40609_OK);
    if (status != ICM40609_OK) return status;

    readings.accel_g = {data.accel.x, data.accel.y, data.accel.z};
    readings.gyro_dps = {data.gyro.x, data.gyro.y, data.gyro.z};
    readings.temperature_c = data.temperature;

    return 0;
}

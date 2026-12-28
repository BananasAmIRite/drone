#include "lis2mdl_reg.h"
#include "lis2mdl_stm32.h"
#include "drone_io.hpp"

// Defined in Core/Src/main.c
extern I2C_HandleTypeDef hi2c1;

static stmdev_ctx_t lis2mdl_io;

int8_t DroneIO::mag_init() {
    lis2mdl_io.read_reg = lis2mdl_read;
    lis2mdl_io.write_reg = lis2mdl_write;
    lis2mdl_io.mdelay = lis2mdl_delay_ms;
    lis2mdl_io.handle = &hi2c1;

    uint8_t id = 0;
    if (lis2mdl_device_id_get(&lis2mdl_io, &id) != 0) return -1;
    if (id != LIS2MDL_ID) return -2;

    if (lis2mdl_sw_reset(&lis2mdl_io) != 0) return -1;

    int32_t status = 0;
    status |= lis2mdl_block_data_update_set(&lis2mdl_io, PROPERTY_ENABLE);
    status |= lis2mdl_data_rate_set(&lis2mdl_io, LIS2MDL_ODR_100Hz);
    status |= lis2mdl_power_mode_set(&lis2mdl_io, LIS2MDL_HIGH_RESOLUTION);
    status |= lis2mdl_set_rst_mode_set(&lis2mdl_io, LIS2MDL_SENS_OFF_CANC_EVERY_ODR);
    status |= lis2mdl_offset_temp_comp_set(&lis2mdl_io, PROPERTY_ENABLE);
    status |= lis2mdl_operating_mode_set(&lis2mdl_io, LIS2MDL_CONTINUOUS_MODE);
    if (status != 0) return -1;

    HAL_Delay(20); // first sample
    return 0;
}

int8_t DroneIO::mag_read(MagReadings& readings) {
    int16_t raw[3] = {};
    readings.available = (lis2mdl_magnetic_raw_get(&lis2mdl_io, raw) == 0);
    if (!readings.available) return -1;

    readings.field_mgauss = {
        lis2mdl_from_lsb_to_mgauss(raw[0]),
        lis2mdl_from_lsb_to_mgauss(raw[1]),
        lis2mdl_from_lsb_to_mgauss(raw[2])
    };
    return 0;
}

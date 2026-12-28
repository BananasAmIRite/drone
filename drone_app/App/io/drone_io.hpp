#pragma once

#include <cstdint>

#include "drone_data.hpp"

enum Propeller {
    PROP_1 = 1, 
    PROP_2 = 2, 
    PROP_3 = 3, 
    PROP_4 = 4
}; 

class DroneIO {
    public: 
        // TODO: add remaining sensor interfaces

        // Barometer (BMP5), implemented in DroneDrivers/bmp5/bmp5_drv.cpp.
        // Both return 0 on success. baro_init() also zeroes altitude at the current height.
        int8_t baro_init();
        int8_t baro_read(BarometerReadings& readings);

        // IMU (ICM-40609-D), implemented in DroneDrivers/icm40609/icm40609_drv.cpp.
        // imu_init() and imu_read() return 0 on success.
        //
        // use_interrupt = false: poll. imu_data_ready() is always true.
        // use_interrupt = true: imu_data_ready() is true once per new sample. Needs the
        // sensor's INT1 wired to a rising-edge EXTI pin, with imu_on_interrupt() called
        // from HAL_GPIO_EXTI_Callback() for that pin.
        int8_t imu_init(bool use_interrupt = false);
        bool imu_data_ready();
        static void imu_on_interrupt();
        int8_t imu_read(ImuReadings& readings);

        // Magnetometer (LIS2MDL), implemented in DroneDrivers/lis2mdl/lis2mdl_drv.cpp.
        // Both return 0 on success.
        int8_t mag_init();
        int8_t mag_read(MagReadings& readings);
        
        // Sets the ESC pulse width in microseconds, limited to 1000 (stop) - 2000 (full).
        // The first call for a propeller starts its output. Does not arm the ESC.
        virtual void set_propeller(Propeller prop, int32_t pulse_us); 
}; 
#pragma once

#include "drone_io.hpp"

class DroneApp {
    private:
        // The current sensor board does not route the IMU INT pins, so leave this off
        static constexpr bool USE_IMU_INTERRUPT = false;

        DroneIO io; 
        DroneData data = {};
        bool baro_ok = false;
        bool imu_ok = false;
        bool mag_ok = false;
    public:
        void start() {
            baro_ok = (io.baro_init() == 0);
            imu_ok = (io.imu_init(USE_IMU_INTERRUPT) == 0);
            mag_ok = (io.mag_init() == 0);
        }

        void loop() {
            if (baro_ok) {
                io.baro_read(data.baro_readings);
            }
            if (imu_ok && io.imu_data_ready()) {
                io.imu_read(data.imu_readings);
            }
            if (mag_ok) {
                io.mag_read(data.mag_readings);
            }
        }
}; 
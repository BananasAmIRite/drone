#pragma once

#include <cstdio>

#include "drone_io.hpp"
#include "stm32h7xx_hal.h"

class DroneApp {
    private:
        // The current sensor board does not route the IMU INT pins, so leave this off
        static constexpr bool USE_IMU_INTERRUPT = false;

        static constexpr uint32_t PRINT_INTERVAL_MS = 100;
        static constexpr uint32_t FLOW_INTERVAL_MS = 10;

        DroneIO io; 
        DroneData data = {};
        bool baro_ok = false;
        bool imu_ok = false;
        bool mag_ok = false;
        bool flow_ok = false;
        bool radio_ok = false;
        uint32_t last_print_ms = 0;
        uint32_t last_flow_ms = 0;

        void print_data() {
            const BarometerReadings& baro = data.baro_readings;
            const ImuReadings& imu = data.imu_readings;
            const MagReadings& mag = data.mag_readings;
            const FlowReadings& flow = data.flow_readings;

            printf("alt %.2f | acc %.2f %.2f %.2f | gyro %.1f %.1f %.1f | mag %.0f %.0f %.0f | flow %d %d q %u\r\n",
                   baro.altitude_meters,
                   imu.accel_g.x, imu.accel_g.y, imu.accel_g.z,
                   imu.gyro_dps.x, imu.gyro_dps.y, imu.gyro_dps.z,
                   mag.field_mgauss.x, mag.field_mgauss.y, mag.field_mgauss.z,
                   flow.delta_x, flow.delta_y, flow.quality);
        }
    public:
        void start() {
            baro_ok = (io.baro_init() == 0);
            imu_ok = (io.imu_init(USE_IMU_INTERRUPT) == 0);
            mag_ok = (io.mag_init() == 0);
            flow_ok = (io.flow_init() == 0);
            radio_ok = (io.radio_init() == 0);

            printf("baro %s, imu %s, mag %s, flow %s, radio %s\r\n",
                   baro_ok ? "ok" : "failed", imu_ok ? "ok" : "failed", mag_ok ? "ok" : "failed",
                   flow_ok ? "ok" : "failed", radio_ok ? "ok" : "failed");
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

            if (flow_ok && HAL_GetTick() - last_flow_ms >= FLOW_INTERVAL_MS) {
                last_flow_ms = HAL_GetTick();
                io.flow_read(data.flow_readings);
            }

            if (radio_ok) {
                const RadioPacket& packet = data.radio_packet;
                if (io.radio_receive(data.radio_packet) == 0 && packet.available) {
                    printf("radio got %u bytes, rssi %d snr %d\r\n", packet.length, packet.rssi_dbm, packet.snr_db);
                }
            }

            if (HAL_GetTick() - last_print_ms >= PRINT_INTERVAL_MS) {
                last_print_ms = HAL_GetTick();
                print_data();
            }
        }
}; 
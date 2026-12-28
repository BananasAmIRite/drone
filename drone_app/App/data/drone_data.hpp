#pragma once

struct BarometerReadings {
    double pressure; 
    double altitude_meters; 
    double altitude_filtered_m;
    bool available; 
}; 

struct Vector3 {
    float x;
    float y;
    float z;
};

// Raw sensor axes, not yet rotated to the drone body frame
struct ImuReadings {
    Vector3 accel_g;
    Vector3 gyro_dps;
    float temperature_c;
    bool available;
};

// Raw sensor axes, no hard-iron or soft-iron correction
struct MagReadings {
    Vector3 field_mgauss;
    bool available;
};

struct DroneData {
    BarometerReadings baro_readings; 
    ImuReadings imu_readings;
    MagReadings mag_readings;
};
#pragma once

#include <cstdint>
#include <Eigen/Core>
#include "quaternion.hpp"

// outputs scaled from 0 to 1

// fl    ^ y   fr
//       |
// z<----o x
// 
// bl          br
struct DroneOutput {
    float fl_output; 
    float fr_output; 
    float bl_output; 
    float br_output; 
};

struct BarometerReadings {
    float pressure; 
    float altitude_meters; 
    float altitude_filtered_m;
    bool available; 
}; 

struct DroneState {
    Eigen::Vector3f position; 
    Eigen::Vector3f velocity; 
    Quaternion attitude;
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

// Optical flow, in raw sensor axes. Counts depend on height and include the drone's own rotation.
struct FlowReadings {
    int16_t delta_x; // counts since the previous read
    int16_t delta_y;
    uint8_t quality; // higher is better
    bool valid;      // false: cannot see the ground well enough, and the deltas are 0
    bool available;
};

struct RadioPacket {
    static constexpr uint8_t MAX_LENGTH = 255;

    uint8_t data[MAX_LENGTH];
    uint8_t length;
    int8_t rssi_dbm; // signal strength
    int8_t snr_db;   // signal to noise ratio
    bool available;  // true if this read returned a new packet
};

struct DroneData {
    BarometerReadings baro_readings; 
    ImuReadings imu_readings;
    MagReadings mag_readings;
    FlowReadings flow_readings;
    RadioPacket radio_packet;
};
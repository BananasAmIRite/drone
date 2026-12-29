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

        // Optical flow (PMW3901), implemented in DroneDrivers/pmw3901/pmw3901_drv.cpp.
        // Both return 0 on success. The sensor adds up motion between reads, so none is lost
        // by reading slowly. It takes about 120 pictures a second; reading faster gains nothing.
        int8_t flow_init();
        int8_t flow_read(FlowReadings& readings);

        // LoRa radio (LR62E), implemented in DroneDrivers/lr62e/lr62e_drv.cpp.
        // All return 0 on success. The radio listens whenever it is not sending.
        //
        // radio_send() starts sending 1-255 bytes and returns without waiting for it to finish.
        // It returns RADIO_BUSY, and sends nothing, while the previous packet is still going out
        // or a received one has not been read yet.
        //
        // radio_receive() has to be called often, also when only sending: it notices that a packet
        // has gone out and goes back to listening. packet.available is true when it returns a new
        // packet. Only the newest is kept, and damaged ones are dropped. An error means the last
        // send failed or the radio stopped responding; if it keeps happening, call radio_init().
        //
        // Connect an antenna before sending. Sending without one can damage the module.
        static constexpr int8_t RADIO_BUSY = 1;
        int8_t radio_init();
        int8_t radio_send(const uint8_t* data, uint8_t length);
        int8_t radio_receive(RadioPacket& packet);
        
        // Sets the ESC pulse width in microseconds, limited to 1000 (stop) - 2000 (full).
        // The first call for a propeller starts its output. Does not arm the ESC.
        virtual void set_propeller(Propeller prop, int32_t pulse_us); 
}; 
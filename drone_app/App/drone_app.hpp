#pragma once

#include <cstddef>
#include <cstdio>

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "drone_io.hpp"
#include "flight/state_machine.hpp"
#include "main.h"
#include "task.h"

// Four threads, highest priority first:
//
//   flight  every 2 ms    IMU, barometer, magnetometer (I2C1), state machine
//   radio   every 2 ms    LR62E (SPI2)
//   flow    every 10 ms   PMW3901 (SPI1)
//   log     every 100 ms  printf (USART2)
//
// Each thread runs its *_start() once, then its *_loop() at a fixed rate.
//
// Rules:
//  - Only one thread uses a bus, so the drivers need no locks.
//  - Only the log thread calls printf(). It is slow, and not safe to call from several threads.
//  - HAL_Delay() keeps lower priority threads from running. Use it in *_start() only.
class DroneApp {
    private:
        // The current sensor board does not route the IMU INT pins, so leave this off
        static constexpr bool USE_IMU_INTERRUPT = false;

        static constexpr uint32_t FLIGHT_PERIOD_MS = 2;
        static constexpr uint32_t RADIO_PERIOD_MS = 2;
        static constexpr uint32_t FLOW_PERIOD_MS = 10;
        static constexpr uint32_t LOG_PERIOD_MS = 100;

        // The barometer and magnetometer have a new sample every 10 ms, so read each on one flight
        // pass in five, and on different passes to spread out the I2C traffic
        static constexpr uint32_t SLOW_SENSOR_PASSES = 10 / FLIGHT_PERIOD_MS;
        static constexpr uint32_t BARO_PASS = 0;
        static constexpr uint32_t MAG_PASS = 2;

        template <size_t STACK_BYTES>
        struct ThreadMemory {
            StaticTask_t control;
            alignas(8) uint8_t stack[STACK_BYTES];
        };

        static inline ThreadMemory<4096> flight_memory;
        static inline ThreadMemory<2048> radio_memory;
        static inline ThreadMemory<2048> flow_memory;
        static inline ThreadMemory<4096> log_memory; // printf() with %f needs a lot of stack

        DroneIO io;

        // TODO: data sharing between threads. Each field below is written by one thread, but the log
        // thread reads all of them with no protection, so it can see a half-updated reading (such as
        // a new x with an old y). That is harmless for printing. Before anything else uses another
        // thread's data (flight reading flow or radio commands), copy whole structs through
        // something like a Shared<T>, and send one-off events such as arm/disarm through a queue.
        DroneData data = {};           // baro, imu, mag: flight. flow: flow. radio: radio.
        uint32_t radio_packets = 0;    // radio: number received
        bool baro_ok = false;          // flight
        bool imu_ok = false;           // flight
        bool mag_ok = false;           // flight
        bool flow_ok = false;          // flow
        bool radio_ok = false;         // radio

        StateMachine state_machine{io, data}; // used by flight only, except current_id()
        uint32_t flight_pass = 0;      // used by flight only
        uint32_t logged_packets = 0;   // used by log only

        // ---- Flight ----

        void flight_start() {
            baro_ok = (io.baro_init() == 0);
            imu_ok = (io.imu_init(USE_IMU_INTERRUPT) == 0);
            mag_ok = (io.mag_init() == 0);

            const bool sensors_ok = baro_ok && imu_ok && mag_ok;
            state_machine.start(sensors_ok ? StateId::DISARMED : StateId::FAULT);
        }

        void flight_loop() {
            if (imu_ok && io.imu_data_ready()) {
                io.imu_read(data.imu_readings);
            }
            if (baro_ok && flight_pass == BARO_PASS) {
                io.baro_read(data.baro_readings);
            }
            if (mag_ok && flight_pass == MAG_PASS) {
                io.mag_read(data.mag_readings);
            }
            flight_pass = (flight_pass + 1) % SLOW_SENSOR_PASSES;

            // TODO: check here for things that apply in every state, such as a disarm command
            state_machine.loop();
        }

        // ---- Radio ----

        void radio_start() {
            radio_ok = (io.radio_init() == 0);
        }

        void radio_loop() {
            if (!radio_ok) return;

            if (io.radio_receive(data.radio_packet) == 0 && data.radio_packet.available) {
                radio_packets++;
                // TODO: decode commands
            }
            // TODO: send telemetry with io.radio_send()
        }

        // ---- Flow ----

        void flow_start() {
            flow_ok = (io.flow_init() == 0);
        }

        void flow_loop() {
            if (flow_ok) {
                io.flow_read(data.flow_readings);
            }
        }

        // ---- Log ----

        // Runs after the other threads have finished their *_start(), because it has the lowest priority
        void log_start() {
            printf("baro %s, imu %s, mag %s, flow %s, radio %s\r\n",
                   baro_ok ? "ok" : "failed", imu_ok ? "ok" : "failed", mag_ok ? "ok" : "failed",
                   flow_ok ? "ok" : "failed", radio_ok ? "ok" : "failed");
        }

        void log_loop() {
            const BarometerReadings& baro = data.baro_readings;
            const ImuReadings& imu = data.imu_readings;
            const MagReadings& mag = data.mag_readings;
            const FlowReadings& flow = data.flow_readings;

            printf("%s | alt %.2f | acc %.2f %.2f %.2f | gyro %.1f %.1f %.1f | mag %.0f %.0f %.0f | flow %d %d q %u\r\n",
                   StateMachine::name(state_machine.current_id()),
                   baro.altitude_meters,
                   imu.accel_g.x, imu.accel_g.y, imu.accel_g.z,
                   imu.gyro_dps.x, imu.gyro_dps.y, imu.gyro_dps.z,
                   mag.field_mgauss.x, mag.field_mgauss.y, mag.field_mgauss.z,
                   flow.delta_x, flow.delta_y, flow.quality);

            const uint32_t packets = radio_packets;
            if (packets != logged_packets) {
                logged_packets = packets;
                const RadioPacket& packet = data.radio_packet;
                printf("radio got %lu packets, last: %u bytes, rssi %d snr %d\r\n",
                       static_cast<unsigned long>(packets), packet.length, packet.rssi_dbm, packet.snr_db);
            }
        }

        // ---- Threads ----

        template <void (DroneApp::*START)(), void (DroneApp::*LOOP)(), uint32_t PERIOD_MS>
        static void run_thread(void* argument) {
            DroneApp& app = *static_cast<DroneApp*>(argument);
            (app.*START)();

            uint32_t next_ms = osKernelGetTickCount(); // 1 tick = 1 ms
            while (true) {
                (app.*LOOP)();

                next_ms += PERIOD_MS;
                if (osDelayUntil(next_ms) != osOK) {
                    // This pass took too long. Skip the missed ones, and let other threads run.
                    osDelay(1);
                    next_ms = osKernelGetTickCount();
                }
            }
        }

        template <size_t STACK_BYTES>
        void create_thread(const char* name, osPriority_t priority, osThreadFunc_t function,
                           ThreadMemory<STACK_BYTES>& memory) {
            osThreadAttr_t attributes = {};
            attributes.name = name;
            attributes.priority = priority;
            attributes.cb_mem = &memory.control;
            attributes.cb_size = sizeof(memory.control);
            attributes.stack_mem = memory.stack;
            attributes.stack_size = STACK_BYTES;

            if (osThreadNew(function, this, &attributes) == nullptr) {
                Error_Handler();
            }
        }

    public:
        // Creates the threads. They start running at osKernelStart(). Do not call HAL_Delay()
        // between here and there: FreeRTOS holds off the interrupt it relies on.
        void start() {
            create_thread("flight", osPriorityRealtime,
                          run_thread<&DroneApp::flight_start, &DroneApp::flight_loop, FLIGHT_PERIOD_MS>, flight_memory);
            create_thread("radio", osPriorityHigh,
                          run_thread<&DroneApp::radio_start, &DroneApp::radio_loop, RADIO_PERIOD_MS>, radio_memory);
            create_thread("flow", osPriorityAboveNormal,
                          run_thread<&DroneApp::flow_start, &DroneApp::flow_loop, FLOW_PERIOD_MS>, flow_memory);
            create_thread("log", osPriorityLow,
                          run_thread<&DroneApp::log_start, &DroneApp::log_loop, LOG_PERIOD_MS>, log_memory);
        }
};

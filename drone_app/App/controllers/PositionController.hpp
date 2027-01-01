#pragma once

#include <cmath>

#include "PIDController.hpp"
#include "TiltController.hpp"

// Fixed to the room: these directions do not turn with the drone
struct PositionControllerInput {
    float pos_y; // forward position at yaw 0 +
    float pos_z; // leftward position at yaw 0 +
};

using PositionControllerOutput = TiltControllerInput;

class PositionController {
    private:
        // inputs: position error, output: target angle
        PIDController y_controller; 
        PIDController z_controller; 

    public:

        PositionController(PIDGains& y_gains, PIDGains& z_gains) : z_controller(z_gains), y_controller(y_gains) {}

        // yaw: the drone's heading in radians, turned left = +
        PositionControllerOutput update(PositionControllerInput setpoint, PositionControllerInput measurement, float yaw, float dt) {
            // how hard to push in each room direction
            const float push_y = y_controller.update(setpoint.pos_y, measurement.pos_y, dt);
            const float push_z = z_controller.update(setpoint.pos_z, measurement.pos_z, dt);

            // the same push, seen from the drone
            const float forward = std::cos(yaw) * push_y + std::sin(yaw) * push_z;
            const float left = -std::sin(yaw) * push_y + std::cos(yaw) * push_z;

            return {
                .theta_z = forward, 
                .theta_y = -left // right down is +
            }; 
        }; 




};
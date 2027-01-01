#pragma once

#include "PIDController.hpp"

struct TiltControllerInput {
    float theta_z; // forward angle, forward down = +
    float theta_y; // rightward angle, right down = +
};

struct TiltControllerOutput {
    float diff_forward; // differential forward, forward = +
    float diff_side; // differential sideways, right down = +
};

class TiltController {
    private:
        // inputs: target angle, output: propeller differential [-1, 1]
        PIDController z_ang_controller; 
        PIDController y_ang_controller; 

    public:

        TiltController(PIDGains& z_gains, PIDGains& y_gains) : z_ang_controller(z_gains), y_ang_controller(y_gains) {}

        TiltControllerOutput update(TiltControllerInput setpoint, TiltControllerInput measurement, float dt) {
            return {
                z_ang_controller.update(setpoint.theta_z, measurement.theta_z, dt),
                y_ang_controller.update(setpoint.theta_y, measurement.theta_y, dt)
            };  
        }; 




};
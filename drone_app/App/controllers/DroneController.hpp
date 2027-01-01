#pragma once

#include "PositionController.hpp"
#include "TiltController.hpp"
#include "drone_data.hpp"

struct DroneConfig {
    PIDGains pos_y_gains; 
    PIDGains pos_z_gains; 
    PIDGains tilt_y_gains;
    PIDGains tilt_z_gains;
    PIDGains alt_gains; 
    float ff_x; 
};

class DroneController {
    private:
        PositionController position_controller; 
        TiltController tilt_controller;
        PIDController altitude_controller; 

        DroneConfig& config; 


    public: 
        DroneController(DroneConfig& config) : config(config), position_controller(config.pos_y_gains, config.pos_z_gains), tilt_controller(config.tilt_z_gains, config.tilt_y_gains), altitude_controller(config.alt_gains) {}

        DroneOutput loop(DroneState& target_state, DroneState& cur_state, float dt) {
            PositionControllerInput cur_lat = {cur_state.position[1], cur_state.position[2]}; 
            PositionControllerInput target_lat = {target_state.position[1], target_state.position[2]}; 

            Eigen::Vector3f cur_rpy = cur_state.attitude.rpy(); 
            // Eigen::Vector3f target_rpy = cur_state.attitude.rpy(); 

            PositionControllerOutput pos_output = position_controller.update(target_lat, cur_lat, cur_rpy[2], dt); 

            TiltControllerInput cur_tilt = {
                .theta_z = cur_rpy[1], // pitch, nose down = +
                .theta_y = cur_rpy[0]  // roll, right side down = +
            }; 
            TiltControllerOutput tilt_output = tilt_controller.update(pos_output, cur_tilt, dt); 

            float alt_output = altitude_controller.update(target_state.position[0], cur_state.position[0], dt) + config.ff_x; 

            // mix outputs
            return {
                .fl_output = alt_output - tilt_output.diff_forward + tilt_output.diff_side, 
                .fr_output = alt_output - tilt_output.diff_forward - tilt_output.diff_side, 
                .bl_output = alt_output + tilt_output.diff_forward + tilt_output.diff_side, 
                .br_output = alt_output + tilt_output.diff_forward - tilt_output.diff_side
            }; 
        }
};
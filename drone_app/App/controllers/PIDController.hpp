#pragma once

struct PIDGains {
    float kp;
    float ki;
    float kd;
};

class PIDController {
    public:
        PIDController(float kp, float ki, float kd) : kp(kp), ki(ki), kd(kd) {}
        PIDController(const PIDGains& gains) : PIDController(gains.kp, gains.ki, gains.kd) {}

        
        float update(float setpoint, float measurement, float dt) {
            float error = setpoint - measurement;

            integral += error * dt;

            // if no prev error, no derivative
            float derivative = has_previous ? (error - previous_error) / dt : 0.0f;
            previous_error = error;
            has_previous = true;

            return kp * error + ki * integral + kd * derivative;
        }

        
        void reset() {
            integral = 0.0f;
            previous_error = 0.0f;
            has_previous = false;
        }

    private:
        float kp;
        float ki;
        float kd;

        float integral = 0.0f;
        float previous_error = 0.0f;
        bool has_previous = false;
};

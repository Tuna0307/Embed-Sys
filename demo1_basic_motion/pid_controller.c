#include "pid_controller.h"
#include <string.h>

void pid_init(pid_controller_t *pid, float kp, float ki, float kd, float setpoint) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->setpoint = setpoint;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output_min = -100.0f;
    pid->output_max = 100.0f;
    pid->last_time = time_us_32();
}

void pid_set_limits(pid_controller_t *pid, float min, float max) {
    pid->output_min = min;
    pid->output_max = max;
}

float pid_update(pid_controller_t *pid, float measured_value) {
    // Calculate time delta
    uint32_t now = time_us_32();
    float dt = (now - pid->last_time) / 1000000.0f; // Convert to seconds
    pid->last_time = now;
    
    // Avoid division by zero
    if (dt <= 0.0f || dt > 1.0f) {
        dt = 0.01f; // Default to 10ms if invalid
    }
    
    // Calculate error
    float error = pid->setpoint - measured_value;
    
    // Proportional term
    float p_term = pid->kp * error;
    
    // Integral term (with anti-windup)
    pid->integral += error * dt;
    // Clamp integral to prevent windup
    float max_integral = (pid->output_max - pid->output_min) / 2.0f;
    if (pid->integral > max_integral) pid->integral = max_integral;
    if (pid->integral < -max_integral) pid->integral = -max_integral;
    float i_term = pid->ki * pid->integral;
    
    // Derivative term
    float derivative = (error - pid->prev_error) / dt;
    float d_term = pid->kd * derivative;
    
    // Save error for next iteration
    pid->prev_error = error;
    
    // Calculate output
    float output = p_term + i_term + d_term;
    
    // Clamp output
    if (output > pid->output_max) output = pid->output_max;
    if (output < pid->output_min) output = pid->output_min;
    
    return output;
}

void pid_reset(pid_controller_t *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->last_time = time_us_32();
}

void pid_set_setpoint(pid_controller_t *pid, float setpoint) {
    pid->setpoint = setpoint;
}

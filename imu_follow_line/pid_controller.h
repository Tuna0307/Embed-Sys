#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "pico/stdlib.h"

typedef struct {
    float kp;           // Proportional gain
    float ki;           // Integral gain
    float kd;           // Derivative gain
    float setpoint;     // Target value
    float integral;     // Accumulated error
    float prev_error;   // Previous error for derivative
    float output_min;   // Minimum output limit
    float output_max;   // Maximum output limit
    uint32_t last_time; // Last update time (microseconds)
} pid_controller_t;

// Initialize PID controller
void pid_init(pid_controller_t *pid, float kp, float ki, float kd, float setpoint);

// Set output limits
void pid_set_limits(pid_controller_t *pid, float min, float max);

// Update PID and get output
float pid_update(pid_controller_t *pid, float measured_value);

// Reset PID state
void pid_reset(pid_controller_t *pid);

// Update setpoint
void pid_set_setpoint(pid_controller_t *pid, float setpoint);

float pid_compute(pid_controller_t *pid, float error);


#endif

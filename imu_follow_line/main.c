#include "../shared/motor_module.h"
#include "../shared/imu_module.h"
#include "../shared/ir_sensor_module.h"
#include "pid_controller.h"
#include <math.h>
#include <stdio.h>

#define BASE_SPEED       20
#define TURN_REDUCTION   25
#define LINE_INTEGRAL_LIM 10.0f

// Provide local defaults for the line-follow PID constants so this test
// target links on its own. If a build that includes different values needs
// to override these, define them via -DLINE_KP=... etc or add a header.
#ifndef LINE_KP
#define LINE_KP 0.60f
#define LINE_KI 0.00f
#define LINE_KD 0.12f
#endif

// State variables
static float line_error_sum = 0.0f;
static float line_last_error = 0.0f;

// IMU and PID
static imu_data_t imu_data;
static pid_controller_t heading_pid;
static float target_heading = 0.0f;

void follow_line_init()
{
    imu_setup();
    imu_calibrate();

    // Initialize heading PID (target = 0 heading error)
    pid_init(&heading_pid, 0.8f, 0.0f, 0.2f, 0.0f);
    pid_set_limits(&heading_pid, -0.5f, 0.5f);  // limit IMU correction strength

    imu_read_filtered(&imu_data);
    target_heading = imu_data.heading;  // store initial straight heading
}

void follow_line()
{
    // === IR LINE PID ===
    bool left_on_black = ir_left_on_black();
    bool right_on_black = ir_right_on_black();
    float error = ir_get_error();

    if (left_on_black && right_on_black)
        error = 0.0f;
    else if (!left_on_black && !right_on_black)
        error = line_last_error;

    line_error_sum += error;
    line_error_sum = fmaxf(-LINE_INTEGRAL_LIM, fminf(LINE_INTEGRAL_LIM, line_error_sum));

    float derivative = error - line_last_error;
    line_last_error = error;

    float line_correction =
        (LINE_KP * error) +
        (LINE_KI * line_error_sum) +
        (LINE_KD * derivative);

    line_correction = fmaxf(-1.0f, fminf(1.0f, line_correction));

    // === IMU HEADING PID ===
    imu_read_filtered(&imu_data);
    float heading_error = target_heading - imu_data.heading;

    // Normalize to -180°..180°
    if (heading_error > 180.0f) heading_error -= 360.0f;
    if (heading_error < -180.0f) heading_error += 360.0f;

    float heading_correction = pid_update(&heading_pid, heading_error);

    // === Adaptive Weighting for Smooth Turns ===
    float imu_weight = 1.0f - fminf(1.0f, fabsf(error) / 3.0f);
    float combined_correction = line_correction + (heading_correction * imu_weight);

    // === MOTOR SPEEDS ===
    int left_speed  = BASE_SPEED - (int)(combined_correction * TURN_REDUCTION);
    int right_speed = BASE_SPEED + (int)(combined_correction * TURN_REDUCTION);

    left_speed  = fmaxf(0, fminf(100, left_speed));
    right_speed = fmaxf(0, fminf(100, right_speed));

    motor_control(LEFT_MOTOR, DIR_FORWARD, left_speed);
    motor_control(RIGHT_MOTOR, DIR_FORWARD, right_speed);

    // === Dynamic Heading Re-Centering ===
    // Update the "straight" direction when the robot is centered on the line
    if (left_on_black && right_on_black)
        target_heading = imu_data.heading;

    // Optional: Telemetry for debugging
    // printf("Err: %.2f | Corr: %.2f | Head: %.2f | IMU Corr: %.2f | W: %.2f\n",
    //        error, line_correction, imu_data.heading, heading_correction, imu_weight);
}

int main() {
    stdio_init_all();
    printf("Initializing motors...\n");
    motor_setup();
    ir_setup();
    printf("[Init] ✓ IR\n");
    follow_line_init();    // <-- sets up IMU + heading PID

    while (true) {
        follow_line();
        sleep_ms(20);      // ~50Hz control rate
    }
}
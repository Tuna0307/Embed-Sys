/**
 * DEMO 1: Basic Motion & Sensing Integration
 *
 * Features:
 * - Encoder-based PID balance control for straight-line driving
 * - IMU data acquisition with complementary filtering
 * - MQTT telemetry (speed, distance, heading, raw/filtered IMU)
 * - Soft-start motor ramping
 *
 * Test: Robot drives straight on empty floor for 5 seconds
 */

#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "motor_module.h"
#include "imu_module.h"
#include "pid_controller.h"
#include "mqtt_telemetry.h"

// Forward declare encoder callback (needed for GPIO interrupt handler)
extern void encoder_callback_internal(uint gpio, uint32_t events);

// GPIO interrupt handler for encoder pins
void gpio_callback(uint gpio, uint32_t events) {
    // Handle encoder interrupts (GP5 = left, GP17 = right)
    if (gpio == 5 || gpio == 17) {
        encoder_callback_internal(gpio, events);
    }
}

// ==== CONFIGURATION ====

// Motor control parameters
#define BASE_SPEED 30                // Base motor speed (0-100%)
#define MOTOR_BIAS 1                 // Bias to compensate for motor imbalance
#define SOFT_START_DURATION_MS 500   // Gradually ramp up speed over 0.5 seconds

// Target speed for PID control
#define TARGET_SPEED_CM_S 20.0f      // Target speed in cm/s

// Speed PID parameters (to maintain target speed)
#define SPEED_KP 0.8f                // Proportional gain
#define SPEED_KI 0.15f               // Integral gain
#define SPEED_KD 0.03f               // Derivative gain

// Balance PID parameters (encoder-based balance correction)
// Uses encoder tick difference: if left > right ticks, robot is drifting right
#define BALANCE_KP 1.0f              // Proportional gain
#define BALANCE_KI 0.35f             // Integral gain for steady-state correction
#define BALANCE_KD 0.15f             // Derivative gain (low to prevent oscillations)
#define BALANCE_CORRECTION_LIMIT 12  // Maximum correction to prevent overcorrection

// IMU Heading Monitoring (for telemetry only - comparison with encoder method)
#define HEADING_DEADBAND 3.0f        // Just for reporting significant drift

// Test duration
#define TEST_DURATION_MS 5000        // Run for 5 seconds

// Encoder and wheel parameters for distance/speed calculation
#define ENCODER_TICKS_PER_REV 20     // Encoder ticks per wheel revolution
#define WHEEL_DIAMETER_CM 6.5f       // Wheel diameter in cm

// ==== GLOBAL VARIABLES ====

// PID controllers
pid_controller_t speed_pid_left;
pid_controller_t speed_pid_right;
pid_controller_t balance_pid;  // Uses encoder difference instead of IMU heading!

// Speed calculation
static int32_t last_left_count = 0;
static int32_t last_right_count = 0;
static uint32_t last_speed_calc_time = 0;

// Encoder tracking for balance control
static int32_t balance_reference_left = 0;
static int32_t balance_reference_right = 0;

// Heading reference (for monitoring/comparison only)
static float initial_heading = 0.0f;
static bool heading_initialized = false;

// ==== FUNCTIONS ====

// Calculate speed in cm/s from encoder ticks
float calculate_speed(int32_t current_count, int32_t *last_count, uint32_t *last_time) {
    uint32_t now = time_us_32();
    float dt = (now - *last_time) / 1000000.0f; // Convert to seconds
    
    if (dt < 0.01f) return 0.0f; // Avoid division by very small numbers
    
    int32_t ticks = current_count - *last_count;
    *last_count = current_count;
    *last_time = now;
    
    // Calculate distance traveled
    float wheel_circumference = M_PI * WHEEL_DIAMETER_CM;
    float distance_cm = (ticks / (float)ENCODER_TICKS_PER_REV) * wheel_circumference;
    
    // Calculate speed
    float speed = distance_cm / dt;
    
    return speed;
}

// Print telemetry data
void print_telemetry(float left_speed, float right_speed, imu_data_t *imu, 
                     uint32_t elapsed_ms, float distance_cm, int left_motor, int right_motor, 
                     float heading_error, int encoder_diff) {
    printf("\n=== TELEMETRY (t=%lu ms) ===\n", elapsed_ms);
    printf("Speed: L=%.2f cm/s, R=%.2f cm/s, Avg=%.2f cm/s\n", 
           left_speed, right_speed, (left_speed + right_speed) / 2.0f);
    printf("Distance: %.2f cm\n", distance_cm);
    printf("IMU Raw: X=%.3fg, Y=%.3fg, Z=%.3fg\n", 
           imu->accel_x_g, imu->accel_y_g, imu->accel_z_g);
    printf("IMU Angles: Pitch=%.1f°, Roll=%.1f°, Heading=%.1f°\n", 
           imu->pitch, imu->roll, imu->heading);
    printf("Encoder Diff: %d ticks (>0=drifting right) | IMU Error: %.1f°\n", encoder_diff, heading_error);
    printf("Motors: L=%d%%, R=%d%% | Encoders: L=%ld, R=%ld\n", 
           left_motor, right_motor, motor_get_left_counts(), motor_get_right_counts());
}

int main() {
    // Initialize stdio for serial output
    stdio_init_all();
    sleep_ms(3000); // Wait for USB connection
    
    printf("\n");
    printf("╔════════════════════════════════════════╗\n");
    printf("║   DEMO 1: Basic Motion & IMU Control  ║\n");
    printf("╚════════════════════════════════════════╝\n\n");
    
    // Initialize modules
    printf("Initializing motors...\n");
    motor_setup();

    // Register GPIO interrupts for encoders (GP5 = left, GP17 = right)
    printf("Registering encoder interrupts...\n");
    gpio_set_irq_enabled_with_callback(5, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &gpio_callback);
    gpio_set_irq_enabled(17, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    printf("✓ Encoder interrupts registered\n");

    printf("Initializing IMU...\n");
    imu_setup();

    sleep_ms(500);
    
    // Initialize WiFi and MQTT
    printf("\n");
    bool mqtt_enabled = mqtt_init();
    
    if (!mqtt_enabled) {
        printf("\n⚠ MQTT disabled - will use serial output only\n");
        printf("  To enable MQTT:\n");
        printf("  1. Edit mqtt_telemetry.h with your WiFi credentials\n");
        printf("  2. Set up an MQTT broker (mosquitto, HiveMQ, etc.)\n");
        printf("  3. Rebuild and upload\n");
    }
    
    sleep_ms(500);
    
    // Calibrate IMU
    printf("\n");
    imu_calibrate();
    
    // Auto-start with timeout for battery operation
    printf("\nPress ENTER to start test (or wait 5 seconds for auto-start)...\n");
    
    uint32_t wait_start = time_us_32();
    bool manual_start = false;
    
    while ((time_us_32() - wait_start) < 3000000) { // 3 second timeout
        if (getchar_timeout_us(100000) != PICO_ERROR_TIMEOUT) { // Check every 100ms
            manual_start = true;
            break;
        }
    }
    
    if (manual_start) {
        printf("✓ Manual start via serial\n\n");
    } else {
        printf("✓ Auto-start (battery mode)\n\n");
    }
    
    // Initialize PID controllers
    pid_init(&speed_pid_left, SPEED_KP, SPEED_KI, SPEED_KD, TARGET_SPEED_CM_S);
    pid_set_limits(&speed_pid_left, -15, 15);

    pid_init(&speed_pid_right, SPEED_KP, SPEED_KI, SPEED_KD, TARGET_SPEED_CM_S);
    pid_set_limits(&speed_pid_right, -15, 15);

    // Balance PID: Use encoder difference to keep robot straight
    // Target = 0 (both encoders should advance equally)
    pid_init(&balance_pid, BALANCE_KP, BALANCE_KI, BALANCE_KD, 0.0f);
    pid_set_limits(&balance_pid, -BALANCE_CORRECTION_LIMIT, BALANCE_CORRECTION_LIMIT);
    
    // Reset counters
    last_left_count = motor_get_left_counts();
    balance_reference_left = last_left_count;
    balance_reference_right = motor_get_right_counts();
    last_right_count = motor_get_right_counts();
    last_speed_calc_time = time_us_32();
    
    printf("\n🚀 Starting straight-line test for %d seconds...\n\n", TEST_DURATION_MS / 1000);
    
    if (mqtt_enabled) {
        mqtt_publish_state("test_started");
    }
    
    uint32_t start_time = time_us_32();
    uint32_t last_telemetry_time = start_time;
    float total_distance = 0.0f;
    float left_speed = 0.0f;  // Persistent speed variables
    float right_speed = 0.0f;
    
    // Main control loop
    while (time_us_32() - start_time < TEST_DURATION_MS * 1000) {
        uint32_t now = time_us_32();
        
        // Read IMU data
        imu_data_t imu_data;
        imu_read_filtered(&imu_data);
        
        // Calculate current speeds
        int32_t left_count = motor_get_left_counts();
        int32_t right_count = motor_get_right_counts();
        
        // Calculate speed every 100ms
        if (now - last_speed_calc_time > 100000) {
            // Time since last calculation
            float dt = (now - last_speed_calc_time) / 1000000.0f;
            
            // Ticks since last calculation
            int32_t left_ticks = left_count - last_left_count;
            int32_t right_ticks = right_count - last_right_count;
            
            // Update last values
            last_left_count = left_count;
            last_right_count = right_count;
            last_speed_calc_time = now;
            
            // Calculate speeds
            float wheel_circumference = M_PI * WHEEL_DIAMETER_CM;
            float left_distance = (left_ticks / (float)ENCODER_TICKS_PER_REV) * wheel_circumference;
            float right_distance = (right_ticks / (float)ENCODER_TICKS_PER_REV) * wheel_circumference;
            
            left_speed = left_distance / dt;
            right_speed = right_distance / dt;
            
            // Track distance
            total_distance += (left_distance + right_distance) / 2.0f;
        }
        
        // Capture initial heading after IMU settles (for monitoring only)
        if (!heading_initialized && now - start_time > 500000) {
            initial_heading = imu_data.heading;
            heading_initialized = true;
            printf("Initial heading locked: %.1f°\n", initial_heading);
        }
        
        // Calculate heading error for monitoring (comparison with encoder method)
        float heading_error = 0.0f;
        
        if (heading_initialized) {
            heading_error = imu_data.heading - initial_heading;
            
            // Normalize to -180 to +180
            if (heading_error > 180.0f) heading_error -= 360.0f;
            if (heading_error < -180.0f) heading_error += 360.0f;
            
            // Apply deadband for reporting
            if (fabs(heading_error) < HEADING_DEADBAND) {
                heading_error = 0.0f;
            }
        }
        
        // Calculate encoder-based balance correction
        int32_t left_diff = left_count - balance_reference_left;
        int32_t right_diff = right_count - balance_reference_right;
        int32_t encoder_difference = left_diff - right_diff;

        // Positive = left turned more (drifting right), Negative = right turned more (drifting left)
        float balance_correction = pid_update(&balance_pid, (float)encoder_difference);

        // Speed PIDs are not used (balance PID handles both speed and direction)
        float left_speed_correction = 0.0f;
        float right_speed_correction = 0.0f;
        
        // Soft start: gradually ramp up speed to avoid jump
        uint32_t elapsed = now - start_time;
        float speed_multiplier = 1.0f;
        if (elapsed < SOFT_START_DURATION_MS * 1000) {
            speed_multiplier = (float)elapsed / (SOFT_START_DURATION_MS * 1000);
            if (speed_multiplier < 0.3f) speed_multiplier = 0.3f; // Minimum 30% even at start
        }
        
        // Apply balance correction to motor speeds
        int left_motor_speed = (int)((BASE_SPEED + MOTOR_BIAS + left_speed_correction + balance_correction) * speed_multiplier);
        int right_motor_speed = (int)((BASE_SPEED + right_speed_correction - balance_correction) * speed_multiplier);
        
        // Clamp to valid range
        if (left_motor_speed < 0) left_motor_speed = 0;
        if (left_motor_speed > 100) left_motor_speed = 100;
        if (right_motor_speed < 0) right_motor_speed = 0;
        if (right_motor_speed > 100) right_motor_speed = 100;
        
        // Apply motor commands
        motor_control(LEFT_MOTOR, DIR_FORWARD, left_motor_speed);
        motor_control(RIGHT_MOTOR, DIR_FORWARD, right_motor_speed);
        
        // MQTT keepalive
        if (mqtt_enabled) {
            mqtt_loop();
        }
        
        // Print telemetry every 500ms
        if (now - last_telemetry_time > 500000) {
            uint32_t elapsed_ms = (now - start_time) / 1000;
            print_telemetry(left_speed, right_speed, &imu_data, 
                          elapsed_ms, total_distance, left_motor_speed, right_motor_speed, 
                          heading_error, encoder_difference);
            
            // Publish to MQTT
            if (mqtt_enabled) {
                mqtt_publish_speed(left_speed, right_speed);
                mqtt_publish_distance(total_distance);
                mqtt_publish_heading(imu_data.heading);
                mqtt_publish_imu_raw(imu_data.accel_x_g, imu_data.accel_y_g, imu_data.accel_z_g);
                mqtt_publish_imu_filtered(imu_data.pitch, imu_data.roll, imu_data.heading);
            }
            
            last_telemetry_time = now;
        }
        
        sleep_ms(10); // 100Hz control loop
    }
    
    // Stop motors
    motor_stop_all();
    
    if (mqtt_enabled) {
        mqtt_publish_state("test_complete");
    }
    
    printf("\n");
    printf("╔════════════════════════════════════════╗\n");
    printf("║          TEST COMPLETE! ✓              ║\n");
    printf("╚════════════════════════════════════════╝\n\n");
    printf("Total Distance: %.2f cm\n", total_distance);
    printf("Final Heading: Check if close to 0° (minimal drift)\n\n");
    
    // Keep running to show final telemetry
    while (true) {
        sleep_ms(1000);
    }
    
    return 0;
}

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/adc.h"
#include "hardware/i2c.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

// Include shared modules directly
#include "../shared/motor_module.h"
#include "../shared/imu_module.h"
#include "../shared/ir_sensor_module.h"
#include "../shared/mqtt_telemetry.h"

// Include demo-specific module
#include "barcode_decoder.h"

// ==================== Configuration ====================
// WiFi and MQTT credentials are in shared/mqtt_telemetry.h

// Forward declare barcode callback (needed for unified GPIO handler)
extern void barcode_gpio_callback_internal(uint gpio, uint32_t events);
extern void encoder_callback_internal(uint gpio, uint32_t events);

// Unified GPIO interrupt handler for ALL GPIO interrupts
void unified_gpio_callback(uint gpio, uint32_t events) {
    // Handle encoder interrupts (GP5, GP17)
    if (gpio == 5 || gpio == 17) {
        encoder_callback_internal(gpio, events);
    }
    // Handle barcode interrupts (GP7)
    else if (gpio == 7) {
        barcode_gpio_callback_internal(gpio, events);
    }
}

// Hardware pins - SINGLE SENSOR LINE FOLLOWING
// LEFT IR SENSOR (GP26/27) = Line Following ONLY
#define LEFT_IR_PIN 26       // GP26 (ADC0) - Analog for PID line following
#define LEFT_IR_DO_PIN 27    // GP27 (GPIO) - Digital output from left sensor
// RIGHT IR SENSOR (GP28/7) = Barcode Detection ONLY
#define RIGHT_IR_PIN 28      // GP28 (ADC2) - Analog (unused for now)
#define RIGHT_IR_DO_PIN 7    // GP7 (GPIO) - Digital output for barcode edge detection
// IMU (GY-511 / LSM303DLHC) is wired to GP2 (SDA) and GP3 (SCL)
// Pins are configured inside imu_setup() via shared/imu_module.c

// Line following parameters
#define BASE_SPEED 25
#define TURN_REDUCTION 20
// Threshold centralized in shared/ir_sensor_module.c (LINE_THRESHOLD)

// Line-lost detection
#define LINE_LOST_THRESHOLD 0.90f  // Error stuck near max for this long = line lost
#define LINE_LOST_TIME_MS 500      // Time threshold for declaring line lost

// PID parameters - SINGLE SENSOR EDGE TRACKING
// Robot rides along the LEFT EDGE of the black line using LEFT sensor (GP26) only
// Error: -1.0 (too far from line, on white) to +1.0 (too far onto line, on black)
// PID smooths oscillation as robot hunts for the edge
#define LINE_KP 0.60f    // Proportional gain (responsiveness)
#define LINE_KI 0.0f     // Integral gain (disabled to prevent windup)
#define LINE_KD 0.30f    // Derivative gain (damping/smoothing)

// IMU turn parameters
#define TURN_SPEED_MAX 30
#define TURN_SPEED_MIN 15
#define TURN_TOLERANCE 5.0f  // degrees (increased from 3.0 for more reliable completion)
#define TURN_SLOWDOWN_ANGLE 30.0f  // Start slowing down when within 30 degrees

// State machine
typedef enum {
    STATE_FOLLOW_LINE,
    STATE_BARCODE_DETECTED,
    STATE_READING_BARCODE,
    STATE_EXECUTE_TURN,
    STATE_STOPPED
} robot_state_t;

// ==================== Global Variables ====================
static bool mqtt_enabled = false;  // Track if MQTT is available
static robot_state_t current_state = STATE_FOLLOW_LINE;
static barcode_command_t pending_command = BARCODE_NONE;
static uint32_t state_entry_time = 0;
static uint32_t junction_count = 0;
static float target_heading = 0.0f;
static float initial_heading = 0.0f;

// PID state for line following
static float line_error_sum = 0.0f;
static float line_last_error = 0.0f;

// Line-lost detection
static uint32_t high_error_start_time = 0;
static bool line_lost = false;

// Telemetry timing
static uint32_t last_telemetry_time = 0;
#define TELEMETRY_INTERVAL_MS 500

// Speed and distance tracking
static float left_speed_cm_s = 0.0f;
static float right_speed_cm_s = 0.0f;
static float total_distance_cm = 0.0f;
static int32_t last_left_encoder = 0;
static int32_t last_right_encoder = 0;
static uint32_t last_speed_time = 0;

// Encoder and wheel parameters
#define ENCODER_TICKS_PER_REV 20
#define WHEEL_DIAMETER_CM 6.5f

// ==================== Helper Functions ====================
const char* state_name(robot_state_t state) {
    switch (state) {
        case STATE_FOLLOW_LINE: return "FOLLOW_LINE";
        case STATE_BARCODE_DETECTED: return "BARCODE_DETECTED";
        case STATE_READING_BARCODE: return "READING_BARCODE";
        case STATE_EXECUTE_TURN: return "EXECUTE_TURN";
        case STATE_STOPPED: return "STOPPED";
        default: return "UNKNOWN";
    }
}

void change_state(robot_state_t new_state) {
    printf("[State] %s -> %s\n", state_name(current_state), state_name(new_state));
    current_state = new_state;
    state_entry_time = time_us_32();
    
    // Publish state change (only if MQTT enabled)
    if (mqtt_enabled) {
        mqtt_publish_state(state_name(new_state));
    }
}

float normalize_angle(float angle) {
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

// ==================== Line Following with PID ====================
void follow_line() {
    // Single-sensor line following using LEFT sensor only (GP26/27)
    uint16_t left_val = ir_read_left();
    bool left_on_black = ir_left_on_black();

    // Calculate speed and distance every 100ms
    uint32_t now = time_us_32();
    if (now - last_speed_time > 100000) {  // 100ms
        int32_t left = motor_get_left_counts();
        int32_t right = motor_get_right_counts();

        // Initialize on first run (avoid huge dt on startup)
        if (last_speed_time == 0) {
            last_left_encoder = left;
            last_right_encoder = right;
            last_speed_time = now;
            left_speed_cm_s = 0.0f;
            right_speed_cm_s = 0.0f;
            // Don't return - continue with PID control
        } else {

        float dt = (now - last_speed_time) / 1000000.0f;  // Convert to seconds

        if (dt > 0.01f && dt < 10.0f) {  // Sanity check: 10ms to 10s (relaxed upper bound)
            // Calculate ticks since last update
            int32_t left_ticks = left - last_left_encoder;
            int32_t right_ticks = right - last_right_encoder;

            // Calculate distance traveled by each wheel
            float wheel_circumference = M_PI * WHEEL_DIAMETER_CM;
            float left_distance = (left_ticks / (float)ENCODER_TICKS_PER_REV) * wheel_circumference;
            float right_distance = (right_ticks / (float)ENCODER_TICKS_PER_REV) * wheel_circumference;

            // Calculate speeds in cm/s
            left_speed_cm_s = left_distance / dt;
            right_speed_cm_s = right_distance / dt;

            // Update total distance (average of both wheels)
            total_distance_cm += (left_distance + right_distance) / 2.0f;
        } else {
            // dt out of range - reset speed to avoid bad calculations
            left_speed_cm_s = 0.0f;
            right_speed_cm_s = 0.0f;
        }

        // ALWAYS update tracking variables (even if dt was bad)
        last_left_encoder = left;
        last_right_encoder = right;
        last_speed_time = now;

        }  // end else (not first run)
    }

    // Calculate line position error using SINGLE sensor (LEFT only)
    // Error ranges from -1.0 (on black) to +1.0 (on white)
    float error = ir_get_error_single();

    // === LINE-LOST DETECTION ===
    // If error is stuck near maximum (±0.90) for too long, the robot is lost
    if (fabsf(error) > LINE_LOST_THRESHOLD) {
        if (high_error_start_time == 0) {
            high_error_start_time = time_us_32();  // Start timer
        } else if ((time_us_32() - high_error_start_time) > (LINE_LOST_TIME_MS * 1000)) {
            if (!line_lost) {
                line_lost = true;
                printf("[LINE LOST] Error stuck at %.2f for %dms\n", error, LINE_LOST_TIME_MS);
                if (mqtt_enabled) {
                    mqtt_publish_custom("robot/line/status", "LOST");
                }
            }
        }
    } else {
        // Error back to normal range - line found again
        if (line_lost) {
            printf("[LINE FOUND] Error back to normal: %.2f\n", error);
            if (mqtt_enabled) {
                mqtt_publish_custom("robot/line/status", "FOUND");
            }
        }
        high_error_start_time = 0;
        line_lost = false;
    }

    // PID calculation
    line_error_sum += error;
    line_error_sum = fmaxf(-10.0f, fminf(10.0f, line_error_sum));  // Anti-windup

    float derivative = error - line_last_error;
    line_last_error = error;

    float correction = (LINE_KP * error) + (LINE_KI * line_error_sum) + (LINE_KD * derivative);
    correction = fmaxf(-1.0f, fminf(1.0f, correction));  // Clamp to [-1, 1]

    // === RECOVERY BEHAVIOR WHEN LINE LOST ===
    int left_speed, right_speed;
    if (line_lost) {
        // When line is lost, reduce speed and use gentler corrections to search
        int search_speed = BASE_SPEED - 10;  // Slower for better control
        float reduced_correction = correction * 0.5f;  // Gentler turns

        left_speed = search_speed - (int)(reduced_correction * TURN_REDUCTION);
        right_speed = search_speed + (int)(reduced_correction * TURN_REDUCTION);
    } else {
        // Normal PID control
        left_speed = BASE_SPEED - (int)(correction * TURN_REDUCTION);
        right_speed = BASE_SPEED + (int)(correction * TURN_REDUCTION);
    }
    
    // Ensure speeds are within valid range
    left_speed = fmaxf(0, fminf(100, left_speed));
    right_speed = fmaxf(0, fminf(100, right_speed));
    
    motor_control(LEFT_MOTOR, DIR_FORWARD, left_speed);
    motor_control(RIGHT_MOTOR, DIR_FORWARD, right_speed);
    
    // Publish PID telemetry every 200ms (only if MQTT enabled)
    // Reduced from 100ms to reduce message queue pressure
    if (mqtt_enabled) {
        static uint32_t last_pid_publish = 0;
        if (time_us_32() - last_pid_publish > 200000) {  // 200ms = 5Hz
            char msg[64];

            // Encoder counts (raw ticks)
            int32_t enc_left = motor_get_left_counts();
            int32_t enc_right = motor_get_right_counts();
            snprintf(msg, sizeof(msg), "L:%d,R:%d", enc_left, enc_right);
            mqtt_publish_custom("robot/encoders", msg);

            // 1. Raw sensor reading (LEFT sensor only for single-sensor mode)
            snprintf(msg, sizeof(msg), "LEFT:%u,BLACK:%d", left_val, left_on_black ? 1 : 0);
            mqtt_publish_custom("robot/pid/sensors", msg);

            // 2. Error value (-1.0 to +1.0)
            snprintf(msg, sizeof(msg), "%.3f", error);
            mqtt_publish_custom("robot/pid/error", msg);

            // 3. PID components (to see which term dominates)
            float p_term = LINE_KP * error;
            float i_term = LINE_KI * line_error_sum;
            float d_term = LINE_KD * derivative;
            snprintf(msg, sizeof(msg), "P:%.3f,I:%.3f,D:%.3f", p_term, i_term, d_term);
            mqtt_publish_custom("robot/pid/components", msg);

            // 4. Final correction value
            snprintf(msg, sizeof(msg), "%.3f", correction);
            mqtt_publish_custom("robot/pid/correction", msg);

            // 5. Motor speeds (to see actual output)
            snprintf(msg, sizeof(msg), "L:%d,R:%d", left_speed, right_speed);
            mqtt_publish_custom("robot/pid/motors", msg);

            // 6. Summary string for easy reading
            snprintf(msg, sizeof(msg), "Err:%.2f|Cor:%.2f|L:%d|R:%d|Lost:%d",
                     error, correction, left_speed, right_speed, line_lost ? 1 : 0);
            mqtt_publish_custom("robot/pid/summary", msg);

            last_pid_publish = time_us_32();
        }
    }
}

// ==================== IMU-Guided Turn ====================
bool execute_turn(float target_angle_offset) {
    imu_data_t imu;
    imu_read_filtered(&imu);
    float current_heading = imu.heading;

    float angle_error = normalize_angle(target_heading - current_heading);

    printf("[Turn] Current: %.1f°, Target: %.1f°, Error: %.1f°\n",
           current_heading, target_heading, angle_error);

    // Check if turn is complete
    if (fabsf(angle_error) < TURN_TOLERANCE) {
        motor_stop_all();
        printf("[Turn] Complete!\n");
        return true;
    }

    // === PROPORTIONAL TURN SPEED ===
    // Slow down as we approach target angle to prevent overshooting
    float abs_error = fabsf(angle_error);
    int turn_speed;

    if (abs_error > TURN_SLOWDOWN_ANGLE) {
        turn_speed = TURN_SPEED_MAX;  // Full speed when far from target
    } else {
        // Linear interpolation from MIN to MAX based on error
        float ratio = abs_error / TURN_SLOWDOWN_ANGLE;
        turn_speed = TURN_SPEED_MIN + (int)((TURN_SPEED_MAX - TURN_SPEED_MIN) * ratio);
    }

    // Turn direction based on error
    if (angle_error > 0) {
        // Turn left (counter-clockwise): left backward, right forward
        motor_control(LEFT_MOTOR, DIR_BACKWARD, turn_speed);
        motor_control(RIGHT_MOTOR, DIR_FORWARD, turn_speed);
    } else {
        // Turn right (clockwise): left forward, right backward
        motor_control(LEFT_MOTOR, DIR_FORWARD, turn_speed);
        motor_control(RIGHT_MOTOR, DIR_BACKWARD, turn_speed);
    }

    return false;
}

// ==================== State Machine ====================
void state_machine_update() {
    uint32_t now = time_us_32();
    uint32_t state_duration_ms = (now - state_entry_time) / 1000;
    
    switch (current_state) {
        case STATE_FOLLOW_LINE:
            // Check for barcode detection (DISABLED - no physical barcodes)
            // Uncomment this block when you have barcodes to test with
            /*
            if (barcode_update()) {
                pending_command = barcode_get_command();
                printf("[Barcode] Detected: %s\n", barcode_command_name(pending_command));

                // === FILTER OUT INVALID COMMANDS ===
                // Only transition if we got a valid command (not NONE or ERROR)
                if (pending_command != BARCODE_NONE && pending_command != BARCODE_ERROR) {
                    // Publish barcode event (only if MQTT enabled)
                    if (mqtt_enabled) {
                        char msg[64];
                        snprintf(msg, sizeof(msg), "%s", barcode_get_string());
                        mqtt_publish_custom("robot/barcode/command", msg);
                    }

                    change_state(STATE_BARCODE_DETECTED);
                    break;
                } else {
                    // Invalid barcode, ignore and reset
                    printf("[Barcode] Invalid command ignored: %s\n", barcode_command_name(pending_command));
                    barcode_reset();
                    pending_command = BARCODE_NONE;
                }
            }
            */

            // Continue line following
            follow_line();
            break;
            
        case STATE_BARCODE_DETECTED:
            // Brief pause after barcode detection
            motor_stop_all();
            if (state_duration_ms > 500) {
                barcode_reset();
                // Transition to execute the barcode command
                if (pending_command != BARCODE_NONE) {
                    change_state(STATE_EXECUTE_TURN);
                } else {
                    change_state(STATE_FOLLOW_LINE);
                }
            }
            break;
            
        case STATE_EXECUTE_TURN:
            // Initialize turn on first entry
            if (state_duration_ms < 10) {
                imu_data_t imu;
                imu_read_filtered(&imu);
                initial_heading = imu.heading;
                
                // Calculate target heading based on command
                switch (pending_command) {
                    case BARCODE_LEFT:
                        target_heading = normalize_angle(initial_heading - 90.0f);
                        printf("[Turn] LEFT: %.1f° -> %.1f°\n", initial_heading, target_heading);
                        break;
                    case BARCODE_RIGHT:
                        target_heading = normalize_angle(initial_heading + 90.0f);
                        printf("[Turn] RIGHT: %.1f° -> %.1f°\n", initial_heading, target_heading);
                        break;
                    default:
                        printf("[Turn] Invalid command, resuming line follow\n");
                        pending_command = BARCODE_NONE;
                        change_state(STATE_FOLLOW_LINE);
                        return;
                }
            }
            
            // Publish turn progress telemetry every 200ms
            if (mqtt_enabled) {
                static uint32_t last_turn_publish = 0;
                if (time_us_32() - last_turn_publish > 200000) {  // 200ms
                    imu_data_t imu;
                    imu_read_filtered(&imu);
                    float angle_error = normalize_angle(target_heading - imu.heading);

                    char msg[64];
                    snprintf(msg, sizeof(msg), "Target:%.1f,Current:%.1f,Error:%.1f",
                             target_heading, imu.heading, angle_error);
                    mqtt_publish_custom("robot/turn/progress", msg);

                    last_turn_publish = time_us_32();
                }
            }

            // Execute turn
            if (execute_turn(target_heading)) {
                // Turn complete, resume line following
                pending_command = BARCODE_NONE;
                line_error_sum = 0.0f;  // Reset PID
                line_last_error = 0.0f;
                high_error_start_time = 0;  // Reset line-lost detection
                line_lost = false;

                // Brief forward movement to get back on line (non-blocking)
                motor_control(LEFT_MOTOR, DIR_FORWARD, BASE_SPEED);
                motor_control(RIGHT_MOTOR, DIR_FORWARD, BASE_SPEED);
                uint32_t move_start = time_us_32();
                while ((time_us_32() - move_start) < 300000) {  // 300ms
                    if (mqtt_enabled) {
                        mqtt_loop();  // Keep MQTT alive during forward movement
                    }
                    sleep_ms(10);
                }

                change_state(STATE_FOLLOW_LINE);
            }
            
            // Timeout after 3 seconds (reduced from 5 for faster recovery)
            if (state_duration_ms > 3000) {
                imu_data_t imu;
                imu_read_filtered(&imu);
                float final_error = normalize_angle(target_heading - imu.heading);

                printf("[Turn] TIMEOUT! Failed to reach target. Error: %.1f°\n", final_error);

                if (mqtt_enabled) {
                    char msg[64];
                    snprintf(msg, sizeof(msg), "TIMEOUT:Err=%.1f", final_error);
                    mqtt_publish_custom("robot/turn/status", msg);
                }

                pending_command = BARCODE_NONE;
                change_state(STATE_FOLLOW_LINE);
            }
            break;
            
        case STATE_STOPPED:
            motor_stop_all();
            printf("[Stopped] Robot halted by STOP command\n");
            break;
    }
}

// ==================== Telemetry ====================
void publish_telemetry() {
    if (!mqtt_enabled) return;  // Skip if MQTT not available

    uint32_t now = time_us_32();
    if (now - last_telemetry_time < TELEMETRY_INTERVAL_MS * 1000) {
        return;
    }
    last_telemetry_time = now;

    // Get IMU data
    imu_data_t imu;
    imu_read_filtered(&imu);

    // Publish speed and distance
    mqtt_publish_speed(left_speed_cm_s, right_speed_cm_s);
    mqtt_publish_distance(total_distance_cm);

    // Publish heading
    mqtt_publish_heading(imu.heading);

    // Publish IMU raw data (shared module only takes 3 params - accel only)
    mqtt_publish_imu_raw(imu.accel_x_g, imu.accel_y_g, imu.accel_z_g);

    // Publish IMU filtered data
    mqtt_publish_imu_filtered(imu.roll, imu.pitch, imu.heading);

    // Publish junction count
    char junc_msg[16];
    snprintf(junc_msg, sizeof(junc_msg), "%d", junction_count);
    mqtt_publish_custom("robot/junction/count", junc_msg);
}

// ==================== Main ====================
int main() {
    // Initialize
    stdio_init_all();
    sleep_ms(2000);  // Wait for USB serial
    
    printf("\n========================================\n");
    printf("Demo 2: Line Following with PID\n");
    printf("========================================\n");
    printf("[Config] IR sensor GP26/27 = Line tracking\n");
    
    // Initialize WiFi and MQTT (optional - robot works without it!)
    mqtt_enabled = mqtt_init();  // Set global variable
    
    if (!mqtt_enabled) {
        printf("\n⚠ WiFi/MQTT disabled - robot will still work!\n");
        printf("  Line following will function normally.\n");
        printf("  Telemetry will be disabled (no MQTT data).\n");
    }
    
    // Initialize hardware modules
    motor_setup();
    ir_setup();

    // Initialize IMU (configures I2C1 on GP2/GP3 internally)
    imu_setup();
    printf("[IMU] Initialized\n");
    // Calibrate accelerometer offsets while robot is stationary
    imu_calibrate();
    printf("[IMU] Calibrated\n");
    
    // Initialize barcode decoder using ONLY RIGHT sensor (GP7) for barcode detection
    // Pass RIGHT_IR_DO_PIN for both parameters so only right sensor is active
    // Left sensor (GP27) is dedicated to line following, not barcode detection
    barcode_init(RIGHT_IR_DO_PIN, RIGHT_IR_DO_PIN);

    // Register unified GPIO interrupt handler (must be after motor_setup and barcode_init)
    printf("\n[GPIO] Registering unified interrupt handler...\n");

    // Enable interrupts for encoder pins (GP5, GP17)
    gpio_set_irq_enabled_with_callback(5, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &unified_gpio_callback);
    gpio_set_irq_enabled(17, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);

    // Enable interrupts for barcode pin (GP7)
    gpio_set_irq_enabled(7, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);

    printf("[GPIO] ✓ Unified handler registered for GP5, GP17 (encoders) and GP7 (barcode)\n");

    printf("\n[Ready] Starting in 5 seconds...\n");
    for (int i = 5; i > 0; i--) {
        printf("%d...\n", i);
        sleep_ms(1000);
    }
    printf("GO!\n\n");
    
    // Publish startup message (only if MQTT enabled)
    if (mqtt_enabled) {
        mqtt_publish_custom("robot/pid/status", "PID_TELEMETRY_ACTIVE");
    }

    // Initialize speed and distance tracking
    last_left_encoder = motor_get_left_counts();
    last_right_encoder = motor_get_right_counts();
    last_speed_time = time_us_32();
    total_distance_cm = 0.0f;
    left_speed_cm_s = 0.0f;
    right_speed_cm_s = 0.0f;
    printf("[Tracking] Speed and distance tracking initialized\n");

    // Enable barcode scanning (scans continuously while line following)
    // DISABLED: No physical barcodes available - uncomment line below to enable when you have barcodes
    // barcode_enable();
    printf("[Barcode] Scanning DISABLED (no physical barcodes available)\n");
    
    change_state(STATE_FOLLOW_LINE);
    
    // Main loop
    while (true) {
        // Update state machine
        state_machine_update();
        
        // Publish telemetry
        publish_telemetry();
        
        // Keep MQTT alive (only if enabled)
        if (mqtt_enabled) {
            mqtt_loop();
        }
        
        sleep_ms(10);  // 100Hz update rate
    }
    
    return 0;
}

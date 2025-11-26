#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/adc.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

// Include shared modules directly
#include "../shared/motor_module.h"
#include "../shared/imu_module.h"
#include "../shared/ir_sensor_module.h"
#include "../shared/mqtt_telemetry.h"
#include "../shared/ultrasonic_module.h"
#include "../shared/servo_module.h"

// ==================== Configuration ====================
#define LEFT_IR_PIN 26
#define RIGHT_IR_PIN 28
#define IMU_SDA_PIN 2
#define IMU_SCL_PIN 3
#define ULTRASONIC_TRIGGER_PIN 1
#define ULTRASONIC_ECHO_PIN 0
#define SERVO_PIN 15
#define SERVO_CENTER_ANGLE 90.0f
#define SERVO_SETTLE_MS 200

#define SCAN_POINTS 9
static const float SCAN_ANGLES[SCAN_POINTS] = {0.0f, 22.5f, 45.0f, 67.5f, 90.0f, 112.5f, 135.0f, 157.5f, 180.0f};

// Line following parameters
#define BASE_SPEED 30
#define TURN_REDUCTION 20

// PID parameters
#define LINE_KP 0.60f
#define LINE_KI 0.0f
#define LINE_KD 0.30f

// Obstacle detection
#define OBSTACLE_DETECT_DISTANCE 18
#define OBSTACLE_TOO_CLOSE 12 
#define SAFE_CLEARANCE 35.0f
#define MINIMUM_VALID_DISTANCE 10.0f
#define MAXIMUM_VALID_DISTANCE 250.0f
#define ULTRASONIC_CHECK_INTERVAL_US 90000

// SIMPLE avoidance - small movements only
#define AVOIDANCE_SPEED 30
#define AVOIDANCE_TURN_DIFF 10         // For gentle turns (phase 1)
#define RETURN_TURN_DIFF 18            // STRONGER turn for returning (phase 3)

// Base timings - will be adjusted based on scan data
#define BASE_TURN_MS 300
#define BASE_FORWARD_MS 150
#define BASE_RETURN_MS 300

// Line rejoin
#define REJOIN_SEARCH_SPEED 25
#define LINE_DETECT_CONFIDENCE 3
#define REJOIN_TIMEOUT_MS 4000

// Simple 3-phase state machine
typedef enum {
    STATE_FOLLOW_LINE,
    STATE_SCANNING,
    STATE_NUDGE_AWAY,
    STATE_NUDGE_FORWARD,
    STATE_NUDGE_BACK,
    STATE_REJOIN_LINE,
    STATE_STOPPED
} robot_state_t;

// ==================== Global Variables ====================
static bool mqtt_enabled = false;
static robot_state_t current_state = STATE_FOLLOW_LINE;
static uint32_t state_entry_time = 0;

// PID state
static float line_error_sum = 0.0f;
static float line_last_error = 0.0f;

// Obstacle detection
static uint32_t last_ultrasonic_check_us = 0;
static uint8_t scan_index = 0;
static float scan_distances_cm[SCAN_POINTS];

// Avoidance state
static float avoid_direction = 0.0f;
static uint32_t rejoin_start_time = 0;
static uint8_t line_detect_count = 0;

// Adaptive timings based on obstacle
static uint32_t turn_duration_ms = BASE_TURN_MS;
static uint32_t forward_duration_ms = BASE_FORWARD_MS;
static uint32_t return_duration_ms = BASE_RETURN_MS;

// ==================== Helper Functions ====================
const char* state_name(robot_state_t state) {
    switch (state) {
        case STATE_FOLLOW_LINE: return "FOLLOW_LINE";
        case STATE_SCANNING: return "SCANNING";
        case STATE_NUDGE_AWAY: return "NUDGE_AWAY";
        case STATE_NUDGE_FORWARD: return "NUDGE_FORWARD";
        case STATE_NUDGE_BACK: return "NUDGE_BACK";
        case STATE_REJOIN_LINE: return "REJOIN_LINE";
        case STATE_STOPPED: return "STOPPED";
        default: return "UNKNOWN";
    }
}

void change_state(robot_state_t new_state) {
    printf("[State] %s -> %s\n", state_name(current_state), state_name(new_state));
    current_state = new_state;
    state_entry_time = time_us_32();
    
    if (new_state == STATE_FOLLOW_LINE) {
        servo_set_enabled(false);
    }
    
    if (mqtt_enabled) {
        mqtt_publish_state(state_name(new_state));
    }
}

bool is_reading_valid(float distance) {
    return (distance >= MINIMUM_VALID_DISTANCE && distance <= MAXIMUM_VALID_DISTANCE);
}

// ==================== Path Selection with Adaptive Timing ====================
typedef struct {
    bool valid;
    float direction;
    char side[6];
    uint32_t turn_ms;
    uint32_t forward_ms;
    uint32_t return_ms;
} avoid_path_t;

avoid_path_t select_avoid_path(void) {
    avoid_path_t path = {false, 0.0f, "", BASE_TURN_MS, BASE_FORWARD_MS, BASE_RETURN_MS};
    
    float left_sum = 0.0f, right_sum = 0.0f;
    int left_count = 0, right_count = 0;
    float left_min = 999.0f, right_min = 999.0f;
    
    // Analyze left side
    for (int i = 0; i < 4; i++) {
        if (is_reading_valid(scan_distances_cm[i])) {
            left_sum += scan_distances_cm[i];
            left_count++;
            if (scan_distances_cm[i] < left_min) left_min = scan_distances_cm[i];
        }
    }
    
    // Analyze right side
    for (int i = 5; i < SCAN_POINTS; i++) {
        if (is_reading_valid(scan_distances_cm[i])) {
            right_sum += scan_distances_cm[i];
            right_count++;
            if (scan_distances_cm[i] < right_min) right_min = scan_distances_cm[i];
        }
    }
    
    float left_avg = (left_count > 0) ? (left_sum / left_count) : 0.0f;
    float right_avg = (right_count > 0) ? (right_sum / right_count) : 0.0f;
    
    printf("[Analyze] L: %.1f cm (%d readings, min=%.1f)\n", left_avg, left_count, left_min);
    printf("[Analyze] R: %.1f cm (%d readings, min=%.1f)\n", right_avg, right_count, right_min);
    
    // Select better side
    if (left_count >= 1 && right_count >= 1) {
        if (left_avg > right_avg) {
            path.valid = true;
            path.direction = -1.0f;
            strcpy(path.side, "LEFT");
        } else {
            path.valid = true;
            path.direction = 1.0f;
            strcpy(path.side, "RIGHT");
        }
    } else if (left_count >= 1) {
        path.valid = true;
        path.direction = -1.0f;
        strcpy(path.side, "LEFT");
    } else if (right_count >= 1) {
        path.valid = true;
        path.direction = 1.0f;
        strcpy(path.side, "RIGHT");
    } else {
        path.valid = false;
        return path;
    }
    
    // Adjust timings based on obstacle distance
    float chosen_avg = (path.direction < 0) ? left_avg : right_avg;
    
    if (chosen_avg < 25.0f) {
        // Very close - need stronger return
        path.turn_ms = 250;
        path.forward_ms = 350;
        path.return_ms = 400;
        printf("[Timing] Close obstacle - extended return\n");
    } else if (chosen_avg < 40.0f) {
        // Medium distance
        path.turn_ms = 300;
        path.forward_ms = 400;
        path.return_ms = 450;
        printf("[Timing] Medium distance - extended return\n");
    } else {
        // Farther away
        path.turn_ms = 350;
        path.forward_ms = 450;
        path.return_ms = 500;
        printf("[Timing] Far obstacle - extended return\n");
    }
    
    return path;
}

// ==================== Execute Movement ====================
void execute_movement(int phase, float direction) {
    int left_speed, right_speed;
    
    if (phase == 1) {
        // NUDGE AWAY - gentle turn
        if (direction < 0) {
            left_speed = AVOIDANCE_SPEED - AVOIDANCE_TURN_DIFF;
            right_speed = AVOIDANCE_SPEED + AVOIDANCE_TURN_DIFF;
        } else {
            left_speed = AVOIDANCE_SPEED + AVOIDANCE_TURN_DIFF;
            right_speed = AVOIDANCE_SPEED - AVOIDANCE_TURN_DIFF;
        }
    } else if (phase == 2) {
        // FORWARD
        left_speed = AVOIDANCE_SPEED;
        right_speed = AVOIDANCE_SPEED;
    } else {
        // NUDGE BACK - STRONGER TURN
        if (direction < 0) {
            // Turned LEFT, now turn RIGHT (STRONGER)
            left_speed = AVOIDANCE_SPEED + RETURN_TURN_DIFF;
            right_speed = AVOIDANCE_SPEED - RETURN_TURN_DIFF;
            printf("[Movement P3] Turning RIGHT STRONG: L=%d R=%d\n", left_speed, right_speed);
        } else {
            // Turned RIGHT, now turn LEFT (STRONGER)
            left_speed = AVOIDANCE_SPEED - RETURN_TURN_DIFF;
            right_speed = AVOIDANCE_SPEED + RETURN_TURN_DIFF;
            printf("[Movement P3] Turning LEFT STRONG: L=%d R=%d\n", left_speed, right_speed);
        }
    }
    
    motor_control(LEFT_MOTOR, DIR_FORWARD, left_speed);
    motor_control(RIGHT_MOTOR, DIR_FORWARD, right_speed);
}

// ==================== Line Following ====================
void follow_line() {
    bool left_on_black = ir_left_on_black();
    bool right_on_black = ir_right_on_black();
    
    float error = ir_get_error();
    
    if (left_on_black && right_on_black) {
        error = 0.0f;
    } else if (!left_on_black && !right_on_black) {
        error = line_last_error;
    }
    
    line_error_sum += error;
    line_error_sum = fmaxf(-10.0f, fminf(10.0f, line_error_sum));
    
    float derivative = error - line_last_error;
    line_last_error = error;
    
    float correction = (LINE_KP * error) + (LINE_KI * line_error_sum) + (LINE_KD * derivative);
    correction = fmaxf(-1.0f, fminf(1.0f, correction));
    
    int left_speed = BASE_SPEED - (int)(correction * TURN_REDUCTION);
    int right_speed = BASE_SPEED + (int)(correction * TURN_REDUCTION);
    
    left_speed = fmaxf(0, fminf(100, left_speed));
    right_speed = fmaxf(0, fminf(100, right_speed));
    
    motor_control(LEFT_MOTOR, DIR_FORWARD, left_speed);
    motor_control(RIGHT_MOTOR, DIR_FORWARD, right_speed);
}

// ==================== Main ====================
int main() {
    stdio_init_all();
    sleep_ms(2000);
    
    printf("\n!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n");
    printf("!!  ADAPTIVE AVOIDANCE - Immediate Recheck After Rejoin    !!\n");
    printf("!!  Build: 2025-10-23 v12 (FINAL FIX)                     !!\n");
    printf("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n\n");
    
    motor_setup();
    printf("[Init] ✓ Motors\n");
    ir_setup();
    printf("[Init] ✓ IR\n");
    imu_setup();
    imu_calibrate();
    printf("[Init] ✓ IMU\n");
    ultrasonic_setup(ULTRASONIC_TRIGGER_PIN, ULTRASONIC_ECHO_PIN);
    printf("[Init] ✓ Ultrasonic\n");
    servo_init(SERVO_PIN);
    printf("[Init] ✓ Servo\n");
    servo_set_enabled(false);
    
    mqtt_enabled = mqtt_init();
    printf("[Init] %s WiFi/MQTT\n\n", mqtt_enabled ? "✓" : "⚠️");
    
    for (int i = 3; i > 0; i--) {
        printf("Starting in %d...\n", i);
        sleep_ms(1000);
    }
    
    printf("GO!\n\n");
    change_state(STATE_FOLLOW_LINE);
    
    uint32_t loop_count = 0;
    
    while (true) {
        loop_count++;
        
        switch (current_state) {
            case STATE_FOLLOW_LINE:
                follow_line();
                
                if ((time_us_32() - last_ultrasonic_check_us) > ULTRASONIC_CHECK_INTERVAL_US) {
                    last_ultrasonic_check_us = time_us_32();
                    uint32_t distance = ultrasonic_get_distance_cm();
                    
                    if (is_reading_valid(distance) && distance < OBSTACLE_DETECT_DISTANCE) {
                        printf("\n[Obstacle] DETECTED at %lu cm!\n", distance);
                        motor_stop_all();

                        // If too close, back up a bit first
                        if (distance < OBSTACLE_TOO_CLOSE) {
                            printf("[Obstacle] TOO CLOSE! Reversing 100ms...\n");
                            motor_control(LEFT_MOTOR, DIR_BACKWARD, 25);
                            motor_control(RIGHT_MOTOR, DIR_BACKWARD, 25);
                            sleep_ms(100);
                            motor_stop_all();
                            sleep_ms(100);
                            printf("[Obstacle] Backup complete. Now scanning...\n");
                        }
                        
                        servo_set_enabled(true);
                        scan_index = 0;
                        servo_set_angle(SCAN_ANGLES[scan_index]);
                        change_state(STATE_SCANNING);
                    }
                }
                break;
                
            case STATE_SCANNING:
                motor_stop_all();
                
                if ((time_us_32() - state_entry_time) < (SERVO_SETTLE_MS * 1000UL)) {
                    break;
                }
                
                uint32_t distance = ultrasonic_get_distance_cm();
                scan_distances_cm[scan_index] = (float)distance;
                printf("[Scan] %.1f°: %.1f cm\n", SCAN_ANGLES[scan_index], scan_distances_cm[scan_index]);
                
                scan_index++;
                if (scan_index < SCAN_POINTS) {
                    servo_set_angle(SCAN_ANGLES[scan_index]);
                    state_entry_time = time_us_32();
                } else {
                    avoid_path_t path = select_avoid_path();
                    
                    if (!path.valid) {
                        printf("[Avoid] NO PATH!\n");
                        change_state(STATE_STOPPED);
                    } else {
                        printf("\n[Avoid] ══════════════════════════════\n");
                        printf("[Avoid] Direction: %s\n", path.side);
                        printf("[Avoid] Turn: %lu ms\n", path.turn_ms);
                        printf("[Avoid] Forward: %lu ms\n", path.forward_ms);
                        printf("[Avoid] Return: %lu ms (STRONG)\n", path.return_ms);
                        printf("[Avoid] ══════════════════════════════\n\n");
                        
                        avoid_direction = path.direction;
                        turn_duration_ms = path.turn_ms;
                        forward_duration_ms = path.forward_ms;
                        return_duration_ms = path.return_ms;
                        
                        servo_set_angle(90.0f);
                        change_state(STATE_NUDGE_AWAY);
                    }
                }
                break;
                
            case STATE_NUDGE_AWAY: {
                execute_movement(1, avoid_direction);
                uint32_t elapsed = (time_us_32() - state_entry_time) / 1000;
                if (elapsed > turn_duration_ms) {
                    printf("[Phase 1] Complete (elapsed=%lu ms)\n", elapsed);
                    change_state(STATE_NUDGE_FORWARD);
                }
                break;
            }
                
            case STATE_NUDGE_FORWARD: {
                execute_movement(2, avoid_direction);
                uint32_t elapsed = (time_us_32() - state_entry_time) / 1000;
                if (elapsed > forward_duration_ms) {
                    printf("[Phase 2] Complete (elapsed=%lu ms)\n", elapsed);
                    change_state(STATE_NUDGE_BACK);
                }
                break;
            }
                
            case STATE_NUDGE_BACK: {
                execute_movement(3, avoid_direction);
                
                uint32_t elapsed = (time_us_32() - state_entry_time) / 1000;
                
                // Debug output every 100ms
                static uint32_t last_debug = 0;
                if (elapsed - last_debug >= 100) {
                    printf("[Phase 3] Turning back... %lu/%lu ms\n", elapsed, return_duration_ms);
                    last_debug = elapsed;
                }
                
                if (elapsed > return_duration_ms) {
                    printf("[Phase 3] Complete (elapsed=%lu ms). Searching for line...\n", elapsed);
                    rejoin_start_time = time_us_32();
                    line_detect_count = 0;
                    change_state(STATE_REJOIN_LINE);
                }
                break;
            }
                
            case STATE_REJOIN_LINE: {
                motor_control(LEFT_MOTOR, DIR_FORWARD, REJOIN_SEARCH_SPEED);
                motor_control(RIGHT_MOTOR, DIR_FORWARD, REJOIN_SEARCH_SPEED);
                
                bool line_found = ir_left_on_black() || ir_right_on_black();
                
                if (line_found) {
                    line_detect_count++;
                    printf("[Rejoin] Line (%d/%d)\n", line_detect_count, LINE_DETECT_CONFIDENCE);
                    
                    if (line_detect_count >= LINE_DETECT_CONFIDENCE) {
                        printf("\n[SUCCESS] ═════════════════════════════\n");
                        printf("[SUCCESS] LINE FOUND!\n");
                        printf("[SUCCESS] ═════════════════════════════\n\n");
                        motor_stop_all();
                        sleep_ms(100);
                        
                        // Reset PID
                        line_error_sum = 0.0f;
                        line_last_error = 0.0f;
                        
                        // CRITICAL: Reset ultrasonic timer to check IMMEDIATELY on next loop
                        last_ultrasonic_check_us = 0;
                        printf("[Rejoin] Ultrasonic timer RESET - will check immediately\n");
                        
                        change_state(STATE_FOLLOW_LINE);
                    }
                } else {
                    line_detect_count = 0;
                }
                
                uint32_t search_time = (time_us_32() - rejoin_start_time) / 1000;
                if (search_time > REJOIN_TIMEOUT_MS) {
                    printf("[Rejoin] TIMEOUT\n");
                    change_state(STATE_STOPPED);
                }
                break;
            }
                
            case STATE_STOPPED:
                motor_stop_all();
                sleep_ms(100);
                break;
        }
        
        sleep_ms(20);
    }
    
    return 0;
}

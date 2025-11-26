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
#include "../shared/servo_module.h"
#include "../shared/ultrasonic/ultrasonic.h"
#include "../shared/ultrasonic/obstacle_detector.h"

// Forward declare encoder callback (needed for GPIO interrupt handler)
extern void encoder_callback_internal(uint gpio, uint32_t events);

// GPIO interrupt handler for encoder interrupts
void gpio_callback(uint gpio, uint32_t events) {
    // Handle encoder interrupts (GP5, GP17) - Left encoder A/B on GP11/GP12, Right on GP16/GP17
    // Note: motor_module uses GP5 and GP17 for encoder channels
    if (gpio == 5 || gpio == 17) {
        encoder_callback_internal(gpio, events);
    }
}

// ==================== Configuration ====================

// Hardware pins - SINGLE SENSOR LINE FOLLOWING
// LEFT IR SENSOR (GP26/27) = Line Following ONLY
#define LEFT_IR_PIN 26       // GP26 (ADC0) - Analog for PID line following
#define LEFT_IR_DO_PIN 27    // GP27 (GPIO) - Digital output from left sensor
// RIGHT IR SENSOR (GP28/7) = Barcode Detection ONLY
#define RIGHT_IR_PIN 28      // GP28 (ADC2) - Analog (unused for now)
#define RIGHT_IR_DO_PIN 7    // GP7 (GPIO) - Digital output for barcode edge detection
// IMU (GY-511 / LSM303DLHC) is wired to GP2 (SDA) and GP3 (SCL)
// Pins are configured inside imu_setup() via shared/imu_module.c

#define IMU_SDA_PIN 2
#define IMU_SCL_PIN 3

#define SCAN_POINTS 9
static const float SCAN_ANGLES[SCAN_POINTS] = {0.0f, 22.5f, 45.0f, 67.5f, 90.0f, 112.5f, 135.0f, 157.5f, 180.0f};

// Line following parameters
#define BASE_SPEED 25
#define TURN_REDUCTION 20

// Line-lost detection
#define LINE_LOST_THRESHOLD 0.90f  // Error stuck near max for this long = line lost
#define LINE_LOST_TIME_MS 500      // Time threshold for declaring line lost

// PID parameters
#define LINE_KP 0.60f
#define LINE_KI 0.0f
#define LINE_KD 0.30f

// Ultrasonic Sensor Configuration
#define ULTRASONIC_TRIGGER_PIN 1
#define ULTRASONIC_ECHO_PIN 0
#define ULTRASONIC_TRIGGER_INTERVAL_MS 100 // how often we trigger new pings
#define OBSTACLE_CHECK_INTERVAL_MS 50      // how often we check logic
#define HIGH_CONFIDENCE_THRESHOLD 0.7f
#define SAFE_RESUME_DISTANCE_CM 35.0f      // Path must be clear beyond this distance to resume
#define PATH_RECHECK_INTERVAL_MS 2000      // Check if path is clear every 2 seconds while stopped

// Servo configuration
#define SERVO_PIN 15
#define SERVO_CENTER_ANGLE 90.0f
#define SERVO_SETTLE_MS 200

typedef enum
{
    LINE_FOLLOWING,
    OBSTACLE_DETECTED,
    TOO_CLOSE
} RobotState;

// ==================== Global Variables ====================
static bool mqtt_enabled = false;  // Track if MQTT is available
static uint32_t junction_count = 0;
RobotState current_state = LINE_FOLLOWING;
static uint32_t state_entry_time = 0;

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

// ultrasonic globals
static ultrasonic_t us_sensor;
static uint32_t last_trigger_ms = 0;
static bool us_measurement_pending = false;

static uint32_t reverse_start_time = 0;
static const uint32_t REVERSE_DURATION_MS = 800; // Reverse for 800ms to get safe distance

static float scan_distances_cm[SCAN_POINTS];
static bool scan_complete = false;
static uint32_t last_path_check_ms = 0;  // For periodic obstacle re-checking

// Helper functions
static bool is_reading_valid(float distance)
{
    return (distance >= ULTRASONIC_MIN_CM && distance <= 250.0f && distance != (float)(uint32_t)-1);
}

// Check if forward path is clear (returns true if safe to resume)
static bool is_path_clear(void)
{
    // Take 3 measurements and require at least 2 to be clear for confidence
    int clear_count = 0;
    int valid_count = 0;
    
    for (int i = 0; i < 3; i++) {
        // Keep MQTT alive during measurements
        if (mqtt_enabled) {
            mqtt_loop();
        }
        
        uint32_t measured = ultrasonic_get_distance_cm_blocking(&us_sensor);
        
        if (measured != (uint32_t)-1) {
            valid_count++;
            if (measured >= SAFE_RESUME_DISTANCE_CM) {
                clear_count++;
            }
        } else {
            // Timeout = no obstacle detected = path clear
            clear_count++;
            valid_count++;
        }
        
        if (i < 2) {
            sleep_ms(50);  // Small delay between measurements
            // Keep MQTT alive during delay
            if (mqtt_enabled) {
                mqtt_loop();
            }
        }
    }
    
    // Path is clear if at least 2 out of 3 measurements show clear path
    bool is_clear = (clear_count >= 2);
    
    if (is_clear) {
        printf("[Path Check] ✓ Path is CLEAR (%d/%d measurements > %.0f cm)\n", 
               clear_count, valid_count, SAFE_RESUME_DISTANCE_CM);
    } else {
        printf("[Path Check] ✗ Path still BLOCKED (%d/%d measurements too close)\n", 
               valid_count - clear_count, valid_count);
    }
    
    return is_clear;
}

void change_state(RobotState new_state, uint32_t now)
{
    if (current_state != new_state)
    {
        printf("[State] %d → %d at %lu ms\n", current_state, new_state, now);
        current_state = new_state;
        state_entry_time = 0; // reset for new state
    }
}

// ==================== Ultrasonic Scanning ====================
void ultrasonic_scan(obstacle_detector_t *detector, uint32_t now)
{
    // Use BLOCKING mode during line following to avoid timing issues with motor PWM interference
    // Non-blocking mode was timing out due to 10ms main loop sleep vs 3ms timeout window
    if ((now - last_trigger_ms) >= ULTRASONIC_TRIGGER_INTERVAL_MS)
    {
        last_trigger_ms = now;

        // Take blocking measurement (works reliably even with motors running)
        uint32_t measured = ultrasonic_get_distance_cm_blocking(&us_sensor);
        float distance_f = (float)measured;

        // Evaluate obstacle status
        obstacle_status_t status = detector_evaluate(detector, distance_f);

        if (measured == (uint32_t)-1)
        {
            // Timeout - no action needed, path likely clear or out of range
        }
        else if (status.obstacle_detected)
        {
            if (status.obstacle_too_close)
            {
                change_state(TOO_CLOSE, now);
            }
            else if (status.confidence >= detector->high_confidence_threshold)
            {
                change_state(OBSTACLE_DETECTED, now);
            }
            // else: Low confidence - keep building confidence over multiple readings
        }
        // else: Path clear - continue line following
    }
}

void perform_obstacle_scan(void)
{
    printf("[Scan] Starting obstacle scan...\n");
    scan_complete = false;

    for (int i = 0; i < SCAN_POINTS; i++)
    {
        // Move servo to scan position
        servo_set_angle(SCAN_ANGLES[i]);
        sleep_ms(SERVO_SETTLE_MS);

        // Keep MQTT alive during scan
        if (mqtt_enabled) {
            mqtt_loop();
        }

        // Take BLOCKING measurement (reliable, avoids timeouts)
        uint32_t measured = ultrasonic_get_distance_cm_blocking(&us_sensor);
        scan_distances_cm[i] = (float)measured;

        if (measured == (uint32_t)-1) {
            printf("[Scan] Angle %.1f°: TIMEOUT\n", SCAN_ANGLES[i]);
        } else {
            printf("[Scan] Angle %.1f°: %.1f cm\n", SCAN_ANGLES[i], scan_distances_cm[i]);
        }
        
        // Keep MQTT alive after each measurement
        if (mqtt_enabled) {
            mqtt_loop();
        }
    }

    // Return servo to center and WAIT for it to physically move
    printf("[Scan] Returning servo to center (90°)...\n");
    servo_set_angle(SERVO_CENTER_ANGLE);
    sleep_ms(SERVO_SETTLE_MS);  // CRITICAL: Let servo move before disabling!
    
    // Keep MQTT alive
    if (mqtt_enabled) {
        mqtt_loop();
    }

    scan_complete = true;
    printf("[Scan] Scan complete\n");

    // ------------------------------
    // 🔍 Post-processing for width
    // ------------------------------
    float background_thresh = 80.0f; // Background (wall) distance in cm
    float valid_thresh = 0.0f;       // Ignore invalid (-1)
    int left_idx = -1, right_idx = -1;

    // Detect edges
    for (int i = 0; i < SCAN_POINTS; i++)
    {
        float d = scan_distances_cm[i];
        if (d > valid_thresh && d < background_thresh)
        {
            if (left_idx == -1)
                left_idx = i; // first detection
            right_idx = i;    // last detection
        }
    }

    if (left_idx != -1 && right_idx != -1 && right_idx > left_idx)
    {
        // Compute average distance across detected range
        float sum = 0.0f;
        int count = 0;
        for (int i = left_idx; i <= right_idx; i++)
        {
            // CRITICAL: Filter out both invalid (-1 timeouts) AND out-of-range values
            if (is_reading_valid(scan_distances_cm[i]) && scan_distances_cm[i] < background_thresh)
            {
                sum += scan_distances_cm[i];
                count++;
            }
        }

        // Only calculate width if we have valid readings
        if (count == 0) {
            printf("[Scan] Warning: No valid readings in detected range\n");
            if (mqtt_enabled) {
                mqtt_publish_custom("robot/obstacle/scan", "No valid readings - all timeouts");
            }
            return;
        }

        float avg_dist = sum / count;
        float angle_left = SCAN_ANGLES[left_idx];
        float angle_right = SCAN_ANGLES[right_idx];

        // Get distances at the edges for better accuracy
        float dist_left = scan_distances_cm[left_idx];
        float dist_right = scan_distances_cm[right_idx];

        // Use average if edge readings are invalid
        if (!is_reading_valid(dist_left)) dist_left = avg_dist;
        if (!is_reading_valid(dist_right)) dist_right = avg_dist;

        // Calculate width using tangent projection method
        // Servo angles: 0° = left, 90° = forward, 180° = right
        // For each edge, calculate its horizontal position relative to robot center

        // Convert angles to radians relative to forward (90° servo = 0° forward)
        float theta_left_rad = (angle_left - 90.0f) * (M_PI / 180.0f);
        float theta_right_rad = (angle_right - 90.0f) * (M_PI / 180.0f);

        // Calculate horizontal (x) position of each edge
        // x = distance × sin(angle_from_forward)
        float x_left = dist_left * sinf(theta_left_rad);
        float x_right = dist_right * sinf(theta_right_rad);

        // Width is the horizontal span between edges
        float width = fabsf(x_right - x_left);

        // Sanity check: width should be reasonable (< 200cm)
        if (width > 200.0f) {
            printf("[Scan] Warning: Calculated width %.1fcm seems unreasonable\n", width);
            width = 200.0f;  // Clamp to max reasonable value
        }

        printf("[Scan] Edge distances: Left=%.1fcm @ %.1f°, Right=%.1fcm @ %.1f°\n",
               dist_left, angle_left, dist_right, angle_right);

        // printf("[Scan] Object detected between %.1f°–%.1f°\n", angle_left, angle_right);
        // printf("[Scan] Average distance: %.1f cm\n", avg_dist);
        // printf("[Scan] Estimated width: %.1f cm\n", width);
        if (mqtt_enabled)
        {
            char msg[128];
            snprintf(msg, sizeof(msg), " Object detected between %.1f°–%.1f° relative to robot\n", angle_left, angle_right );
            mqtt_publish_custom("robot/obstacle/scan", msg);

            snprintf(msg, sizeof(msg), " Average distance: %.1f cm\n", avg_dist );
            mqtt_publish_custom("robot/obstacle/scan", msg);

            snprintf(msg, sizeof(msg), " Estimated width: %.1f cm\n", width );
            mqtt_publish_custom("robot/obstacle/scan", msg);
        }
    }
    else
    {
        printf("[Scan] No object detected\n");
        if (mqtt_enabled)
        {
            char msg[64] = " No object detected\n";
            mqtt_publish_custom("robot/obstacle/scan", msg);
        }
    }
}

// handle functions
void handle_too_close(uint32_t now)
{
    static bool reverse_started = false;
    char msg[64];

    // Start reversing if we just entered this state
    if (!reverse_started)
    {
        motor_stop_all();
        // Reset speed variables to 0 since robot is stopped
        left_speed_cm_s = 0.0f;
        right_speed_cm_s = 0.0f;
        sleep_ms(100);
        printf("[Too Close] Starting reverse maneuver...\n");
        
        if (mqtt_enabled) {
            snprintf(msg, sizeof(msg), " Too close to obstacle! Starting reverse maneuver at %lums\n", now);
            mqtt_publish_custom("robot/obstacle/too_close", msg);
        }

        motor_control(LEFT_MOTOR, DIR_BACKWARD, 15);
        motor_control(RIGHT_MOTOR, DIR_BACKWARD, 15);
        reverse_start_time = now;
        reverse_started = true;
        return;
    }

    // Check if we've reversed enough (800ms)
    if (now - reverse_start_time > REVERSE_DURATION_MS)
    {
        printf("[Too Close] Reverse complete - transitioning to scan\n");
        if (mqtt_enabled) {
            snprintf(msg, sizeof(msg), "Reverse complete at %lums - scanning obstacle", now);
            mqtt_publish_custom("robot/obstacle/too_close", msg);
        }
        motor_stop_all();
        reverse_started = false;
        // Transition to OBSTACLE_DETECTED to perform scan
        change_state(OBSTACLE_DETECTED, now);
        return;
    }

    // Continue reversing
    printf("[Too Close] Reversing... %lums remaining\n", REVERSE_DURATION_MS - (now - reverse_start_time));
    if (mqtt_enabled) {
        snprintf(msg, sizeof(msg), "Reversing... %lums", now - reverse_start_time);
        mqtt_publish_custom("robot/obstacle/reversing", msg);
    }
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

int main() {
    // Initialize
    stdio_init_all();
    sleep_ms(2000);  // Wait for USB serial
    
    printf("\n========================================\n");
    printf("Demo 3: Obstacle Detection\n");
    printf("        + Avoidance + Telemetry\n");
    printf("========================================\n");
    printf("[Config] LEFT sensor (GP26/27) = Line Following\n");
    printf("[Config] RIGHT sensor (GP28/7) = Barcode Detection\n");
    
    // Initialize WiFi and MQTT (optional - robot works without it!)
    mqtt_enabled = mqtt_init();  // Set global variable
    
    if (!mqtt_enabled) {
        printf("\n⚠ WiFi/MQTT disabled - robot will still work!\n");
        printf("  Line following and barcode navigation will function normally.\n");
        printf("  PID telemetry will be disabled (no MQTT data).\n");
    }

    motor_setup();
    printf("[Init] ✓ Motors\n");

    // Register GPIO interrupt handler for encoders (must be after motor_setup)
    printf("\n[GPIO] Registering encoder interrupt handler...\n");
    // Enable interrupts for encoder pins (GP5, GP17)
    gpio_set_irq_enabled_with_callback(5, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &gpio_callback);
    gpio_set_irq_enabled(17, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    printf("[GPIO] ✓ Encoder interrupts enabled for GP5, GP17\n\n");

    ir_setup();
    printf("[Init] ✓ IR\n");
    imu_setup();
    imu_calibrate();
    printf("[Init] ✓ IMU\n");

    // ultrasonic setup
    ultrasonic_init(&us_sensor, ULTRASONIC_TRIGGER_PIN, ULTRASONIC_ECHO_PIN);
    printf("[Init] ✓ Ultrasonic sensor initialized (min range: %d cm)\n", ULTRASONIC_MIN_CM);
    obstacle_detector_t detector;
    detector_init(&detector);
    last_trigger_ms = to_ms_since_boot(get_absolute_time()) - ULTRASONIC_TRIGGER_INTERVAL_MS;

    // servo setup - CRITICAL: Set to center (90°) for forward-facing ultrasonic
    servo_init(SERVO_PIN);
    printf("[Init] ✓ Servo initialized, positioning to center (90°)...\n");
    sleep_ms(SERVO_SETTLE_MS);  // Let servo physically move to 90° before disabling
    printf("[Init] ✓ Servo centered and ready\n");
    // Keep servo ENABLED during line following so it maintains 90° position
    // (Otherwise it loses power and drifts, pointing ultrasonic sensor away from forward)

    uint32_t loop_count = 0;
    while (true)
    {
        loop_count++;
        uint32_t now = to_ms_since_boot(get_absolute_time());

        // Only proceed with other states if not in TOO_CLOSE
        switch (current_state)
        {
        case LINE_FOLLOWING:
            // Poll ultrasonic for obstacles while line following
            ultrasonic_scan(&detector, now);

            // If ultrasonic_scan changed state to TOO_CLOSE or OBSTACLE_DETECTED, break out
            if (current_state != LINE_FOLLOWING) {
                break;
            }

            // Call follow_line() every iteration (like demo2)
            // This ensures speed/distance tracking updates frequently
            follow_line();
            break;

        case TOO_CLOSE:
            handle_too_close(now);
            break;

        case OBSTACLE_DETECTED:
            // First time entering this state - perform scan ONCE
            if (state_entry_time == 0)
            {
                state_entry_time = now;

                // CRITICAL: Stop the motors immediately!
                motor_stop_all();
                // Reset speed variables to 0 since robot is stopped
                left_speed_cm_s = 0.0f;
                right_speed_cm_s = 0.0f;
                sleep_ms(100);

                printf("[Obstacle] ⚠ STOPPING - Obstacle detected!\n");
                char msg[128];
                if (mqtt_enabled) {
                    snprintf(msg, sizeof(msg), "Obstacle detected at %lums - STOPPED", now);
                    mqtt_publish_custom("robot/obstacle/detected", msg);
                }

                // Enable servo and perform scan
                servo_set_enabled(true);
                sleep_ms(100);  // Let servo power stabilize
                
                // Keep MQTT alive during servo stabilization
                if (mqtt_enabled) {
                    mqtt_loop();
                }
                
                perform_obstacle_scan();

                // Servo is already back at 90° center position after scan
                // Now check if forward path is clear
                printf("[Obstacle] Checking if forward path is clear...\n");
                sleep_ms(200);  // Let servo fully settle at center
                
                // Keep MQTT alive during settle period
                if (mqtt_enabled) {
                    mqtt_loop();
                }
                
                if (is_path_clear()) {
                    // Path is clear! Resume line following immediately
                    printf("[Obstacle] ✓ Path clear after scan - resuming line following!\n");
                    if (mqtt_enabled) {
                        mqtt_publish_custom("robot/obstacle/status", "Path clear - resuming line following");
                    }
                    
                    // Disable servo to save power
                    servo_set_enabled(false);
                    
                    // Reset detector state for next obstacle
                    detector_init(&detector);
                    
                    // Transition back to line following
                    change_state(LINE_FOLLOWING, now);
                } else {
                    // Path still blocked - stay stopped and keep checking
                    printf("[Obstacle] ✗ Path still blocked - waiting for obstacle to be removed\n");
                    printf("[Obstacle] Will recheck every %d seconds...\n", PATH_RECHECK_INTERVAL_MS / 1000);
                    if (mqtt_enabled) {
                        mqtt_publish_custom("robot/obstacle/status", "Path blocked - waiting for clearance");
                    }
                    
                    // Disable servo to save power while waiting
                    servo_set_enabled(false);
                    
                    // Initialize recheck timer
                    last_path_check_ms = now;
                }
            }
            else
            {
                // We're waiting for obstacle to be removed - check periodically
                if ((now - last_path_check_ms) >= PATH_RECHECK_INTERVAL_MS)
                {
                    last_path_check_ms = now;
                    
                    printf("[Obstacle] Rechecking forward path...\n");
                    
                    // Servo should still be at 90° (we disabled it there)
                    // Just enable briefly for measurement
                    servo_set_enabled(true);
                    sleep_ms(200);  // Let servo stabilize
                    
                    // Keep MQTT alive during servo stabilization
                    if (mqtt_enabled) {
                        mqtt_loop();
                    }
                    
                    if (is_path_clear()) {
                        // Path is now clear! Resume
                        printf("[Obstacle] ✓ Obstacle removed - resuming line following!\n");
                        if (mqtt_enabled) {
                            mqtt_publish_custom("robot/obstacle/status", "Obstacle removed - resuming");
                        }
                        
                        // Disable servo
                        servo_set_enabled(false);
                        
                        // Reset detector state
                        detector_init(&detector);
                        
                        // Transition back to line following
                        change_state(LINE_FOLLOWING, now);
                    } else {
                        // Still blocked
                        printf("[Obstacle] ✗ Still blocked - continuing to wait...\n");
                        servo_set_enabled(false);  // Save power
                    }
                }
            }
            // Robot remains stopped while in this state
            break;
        }

        // Publish telemetry data (runs in all states)
        publish_telemetry();

        // MQTT maintenance (if enabled)
        if (mqtt_enabled) {
            mqtt_loop();
        }

        // Rate limit to 100Hz (like demo2)
        sleep_ms(10);
    }

    return 0;
}

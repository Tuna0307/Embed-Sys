#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/adc.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <float.h>

#include <config.h>
#include "pid_controller.h"

#include "../shared/servo_module.h"
#include "../shared/ultrasonic/ultrasonic.h"
#include "../shared/ultrasonic/obstacle_detector.h"
#include "../shared/motor_module.h"
#include "../shared/imu_module.h"
#include "../shared/ir_sensor_module.h"
#include "../shared/mqtt_telemetry.h"

typedef enum
{
    LINE_FOLLOWING,     // 0
    OBSTACLE_DETECTED,  // 1
    TOO_CLOSE,          // 2
    DECIDING_AVOIDANCE, // 3
    AVOIDING_LEFT,      // 4
    AVOIDING_RIGHT,     // 5
    RETURNING_TO_LINE   // 6
} RobotState;

extern void encoder_callback_internal(uint gpio, uint32_t events);

// GPIO interrupt handler for encoder interrupts
void gpio_callback(uint gpio, uint32_t events)
{
    // Handle encoder interrupts (GP5, GP17) - Left encoder A/B on GP11/GP12, Right on GP16/GP17
    // Note: motor_module uses GP5 and GP17 for encoder channels
    if (gpio == 5 || gpio == 17)
    {
        encoder_callback_internal(gpio, events);
    }
}

// ==================== Global Variables ====================
static bool mqtt_enabled = false;
RobotState current_state = LINE_FOLLOWING;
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

// ultrasonic globals
static ultrasonic_t us_sensor;
static uint32_t last_trigger_ms = 0;
static bool us_measurement_pending = false;

// line follow timing
static uint32_t last_line_ms = 0;
static const uint32_t LINE_LOOP_MS = 20;

static uint32_t reverse_start_time = 0;
static const uint32_t MAX_REVERSE_TIME_MS = 3000; // Safety timeout

static float scan_distances_cm[SCAN_POINTS];
static bool scan_complete = false;

// obstacle avoidance globals
static float obstacle_center_angle = 0.0f;
static float obstacle_width_cm = 0.0f;
static float avoid_direction = 1.0f; // +1 for right, -1 for left
static uint32_t avoid_start_time = 0;
static float return_heading = 0.0f;

// PID controllers
static pid_controller_t heading_pid;     // For avoidance and return-to-line
static pid_controller_t line_follow_pid; // For line following
static bool pids_initialized = false;

// Heading PID parameters (tuned for gentle, stable turns)
#define HEADING_KP 1.0f
#define HEADING_KI 0.35f
#define HEADING_KD 0.15f
#define HEADING_OUTPUT_LIMIT 12.0f // Max correction to prevent over-turning

// Helper functions
static bool is_reading_valid(float distance)
{
    return (distance >= ULTRASONIC_MIN_CM && distance <= 250.0f && distance != (float)(uint32_t)-1);
}

static inline int is_valid_distance(float d)
{
    // Reject NaN, Inf, and absurdly large values (from (uint32_t)-1)
    return isfinite(d) && d > 0.0f && d < 500.0f;
}

static float median_of(float *arr, int n)
{
    if (n <= 0)
        return -1.0f;

    float tmp[16];
    for (int i = 0; i < n; i++)
        tmp[i] = arr[i];

    // Sort small array
    for (int i = 0; i < n - 1; i++)
        for (int j = i + 1; j < n; j++)
            if (tmp[i] > tmp[j])
            {
                float t = tmp[i];
                tmp[i] = tmp[j];
                tmp[j] = t;
            }

    // Median
    return (n & 1) ? tmp[n / 2]
                   : 0.5f * (tmp[n / 2 - 1] + tmp[n / 2]);
}

static float compute_background_threshold_auto(void)
{
    float max_valid = 0.0f;

    for (int i = 0; i < SCAN_POINTS; i++)
    {
        float d = scan_distances_cm[i];
        if (is_valid_distance(d) && d > max_valid)
            max_valid = d;
    }

    // Safety margin
    float threshold = max_valid - 10.0f;
    if (threshold < 15.0f)
        threshold = 15.0f;

    return threshold;
}

void change_state(RobotState new_state, uint32_t now)
{
    if (current_state != new_state)
    {
        printf("[State] %d → %d at %lu ms\n", current_state, new_state, now);

        // State exit cleanup
        switch (current_state)
        {
        case LINE_FOLLOWING:
            // Reset line following PID when leaving line following
            line_error_sum = 0.0f;
            line_last_error = 0.0f;
            break;

        case OBSTACLE_DETECTED:
            // Cleanup for obstacle detected state
            break;

        default:
            break;
        }

        // State entry initialization
        switch (new_state)
        {
        case OBSTACLE_DETECTED:
        case TOO_CLOSE:
            // IMMEDIATELY STOP MOTORS for safety
            motor_control(LEFT_MOTOR, DIR_FORWARD, 0);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, 0);
            printf("[State] MOTORS STOPPED for safety\n");
            break;

        case DECIDING_AVOIDANCE:
            // Stop motors and prepare for avoidance decision
            motor_control(LEFT_MOTOR, DIR_FORWARD, 0);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, 0);
            break;

        case LINE_FOLLOWING:
            // Reset line tracking variables
            high_error_start_time = 0;
            line_lost = false;
            printf("[State] Resuming line following\n");
            break;

        default:
            break;
        }

        current_state = new_state;
        state_entry_time = now; // reset for new state
    }
}

/**
 * @brief Normalize heading error to [-180, 180] range
 */
float normalize_heading_error(float error)
{
    while (error > 180.0f)
        error -= 360.0f;
    while (error < -180.0f)
        error += 360.0f;
    return error;
}

// ==================== Ultrasonic Scanning ====================
void ultrasonic_scan(obstacle_detector_t *detector, uint32_t now)
{
    if (current_state >= DECIDING_AVOIDANCE && current_state <= RETURNING_TO_LINE)
    {
        return;
    }
    
    if ((now - last_trigger_ms) >= ULTRASONIC_TRIGGER_INTERVAL_MS)
    {
        last_trigger_ms = now;

        uint32_t measured = ultrasonic_get_distance_cm_blocking(&us_sensor);
        float distance_f = (float)measured;

        obstacle_status_t status = detector_evaluate(detector, distance_f);

        if (measured == (uint32_t)-1)
        {
            // Timeout - path likely clear
            if (current_state == OBSTACLE_DETECTED || current_state == TOO_CLOSE) {
                printf("[ULTRASONIC] Timeout - obstacle may have cleared\n");
                // Don't change state here - let the state-specific re-evaluation handle it
            }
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
        }
        else 
        {
            // Path is clear - if we were in obstacle states due to previous detection,
            // the state-specific re-evaluation will handle clearing
        }
    }
}

// Add this helper function
bool is_obstacle_still_present(obstacle_detector_t *detector, uint32_t now) {
    uint32_t distance;
    ultrasonic_start(&us_sensor);
    
    uint32_t start = to_ms_since_boot(get_absolute_time());
    while (to_ms_since_boot(get_absolute_time()) - start < 50) {
        if (ultrasonic_read_nonblocking(&us_sensor, &distance)) {
            float distance_f = (float)distance;
            obstacle_status_t status = detector_evaluate(detector, distance_f);
            return status.obstacle_detected;
        }
        sleep_ms(1);
    }
    return true; // If we can't read, assume obstacle is still there
}

void compute_obstacle_width(void)
{
    // Auto-detect background (wall) distance
    float background_thresh = compute_background_threshold_auto();
    printf("[Scan] Auto background threshold = %.1f cm\n", background_thresh);

    int left_idx = -1;
    int right_idx = -1;
    int consec = 0;

    // --- Robust edge detection using cluster detection ---
    for (int i = 0; i < SCAN_POINTS; i++)
    {
        float d = scan_distances_cm[i];

        if (is_valid_distance(d) &&
            d < background_thresh &&
            d < MAX_OBJECT_DISTANCE_CM)
        {
            consec++;

            if (consec == MIN_EDGE_CONSEC && left_idx == -1)
                left_idx = i - (MIN_EDGE_CONSEC - 1);

            if (consec >= MIN_EDGE_CONSEC)
                right_idx = i;
        }
        else
        {
            consec = 0;
        }
    }

    // No usable object cluster
    if (left_idx == -1 || right_idx == -1 || right_idx <= left_idx)
    {
        printf("[Scan] No valid object cluster found.\n");
        return;
    }

    float angle_left = SCAN_ANGLES[left_idx];
    float angle_right = SCAN_ANGLES[right_idx];
    float angle_span = fabsf(angle_right - angle_left);

    // --- Median distance across cluster ---
    float cluster[SCAN_POINTS];
    int cluster_n = 0;

    for (int i = left_idx; i <= right_idx; i++)
        if (is_valid_distance(scan_distances_cm[i]))
            cluster[cluster_n++] = scan_distances_cm[i];

    float d_center = (cluster_n > 0) ? median_of(cluster, cluster_n) : 0.0f;

    if (d_center <= 0)
    {
        printf("[Scan] Bad center distance.\n");
        return;
    }

    // -----------------------------------------------------
    // NEW WIDTH CALCULATION — Chord formula:
    //     width = 2 * d_center * sin(angle_span / 2)
    // -----------------------------------------------------
    float half_rad = (angle_span * 0.5f) * (M_PI / 180.0f);
    float width = 2.0f * d_center * sinf(half_rad);

    if (!isfinite(width) || width <= 0.0f || width > 1000.0f)
    {
        printf("[Scan] Invalid width calculation.\n");
        return;
    }

    printf("\n====== WIDTH ESTIMATION ======\n");
    printf("Object edges: %.1f° to %.1f°\n", angle_left, angle_right);
    printf("Angle span: %.1f°\n", angle_span);
    printf("Center distance (median): %.1f cm\n", d_center);
    printf("Cluster size: %d points\n", cluster_n);
    printf("Estimated width: %.1f cm\n", width);
    printf("================================\n\n");

    obstacle_width_cm = width;
    obstacle_center_angle = (angle_left + angle_right) / 2.0f;

    printf("[AVOIDANCE] Center angle: %.1f°, Width: %.1fcm\n",
           obstacle_center_angle, obstacle_width_cm);
}

void perform_obstacle_scan(void)
{
    printf("[Scan] Starting obstacle scan...\n");
    // ENSURE SERVO IS ENABLED
    servo_set_enabled(true);
    sleep_ms(100); // Allow servo to power up
    scan_complete = false;

    for (int i = 0; i < SCAN_POINTS; i++)
    {
        servo_set_angle(SCAN_ANGLES[i]);
        sleep_ms(SERVO_SETTLE_MS);

        float samples[MAX_MEASURE_ATTEMPTS];
        int sample_count = 0;

        // --- Multiple attempts per angle ---
        for (int attempt = 0; attempt < MAX_MEASURE_ATTEMPTS; attempt++)
        {
            ultrasonic_start(&us_sensor);
            us_measurement_pending = true;

            uint32_t start_time = to_ms_since_boot(get_absolute_time());

            while (us_measurement_pending)
            {
                uint32_t raw;

                if (ultrasonic_read_nonblocking(&us_sensor, &raw))
                {
                    us_measurement_pending = false;

                    float m = (float)raw;

                    if (is_reading_valid(m) && is_valid_distance(m))
                        samples[sample_count++] = m;

                    break;
                }

                if (to_ms_since_boot(get_absolute_time()) - start_time > MEASURE_TIMEOUT_MS)
                {
                    us_measurement_pending = false;
                    break;
                }

                tight_loop_contents();
            }

            sleep_ms(5);
        }

        float final = (sample_count > 0)
                          ? median_of(samples, sample_count)
                          : -1.0f;

        scan_distances_cm[i] = final;

        if (final > 0)
            printf("[Scan] Angle %.1f°: %.1f cm (%d samples)\n",
                   SCAN_ANGLES[i], final, sample_count);
        else
            printf("[Scan] Angle %.1f°: Timeout (%d attempts)\n",
                   SCAN_ANGLES[i], MAX_MEASURE_ATTEMPTS);
    }

    // Reset servo
    servo_set_angle(SERVO_CENTER_ANGLE);
    scan_complete = true;

    printf("[Scan] Scan complete\n");

    // Now compute width
    compute_obstacle_width();
}

void decide_avoidance_direction(void)
{
    // Strategy: Avoid to the side with more space
    float left_space = scan_distances_cm[0];                // Leftmost reading (45°)
    float right_space = scan_distances_cm[SCAN_POINTS - 1]; // Rightmost reading (135°)

    printf("[DECISION] Left space: %.1fcm, Right space: %.1fcm\n",
           left_space, right_space);

    // Choose direction with more clearance
    if (left_space > right_space && left_space > 30.0f)
    {
        avoid_direction = -1.0f; // Avoid left
        printf("[DECISION] Avoiding LEFT (more space: %.1fcm)\n", left_space);
    }
    else if (right_space > 30.0f)
    {
        avoid_direction = 1.0f; // Avoid right
        printf("[DECISION] Avoiding RIGHT (more space: %.1fcm)\n", right_space);
    }
    else
    {
        // Both sides are tight, choose based on obstacle position
        if (obstacle_center_angle < 90.0f)
        {
            avoid_direction = 1.0f; // Obstacle left, go right
            printf("[DECISION] Defaulting RIGHT (obstacle left)\n");
        }
        else
        {
            avoid_direction = -1.0f; // Obstacle right, go left
            printf("[DECISION] Defaulting LEFT (obstacle right)\n");
        }
    }

    // Store current heading for return navigation
    return_heading = imu_get_yaw();
    printf("[DECISION] Stored return heading: %.1f°\n", return_heading);
}

void execute_avoidance(uint32_t now)
{
    printf("[AVOIDANCE] execute_avoidance - state: %d, entry_time: %lu\n", current_state, state_entry_time);

    int base_speed = BASE_SPEED - 5; // Slightly slower than line following

    switch (current_state)
    {
    case DECIDING_AVOIDANCE:
        printf("[AVOIDANCE] In DECIDING_AVOIDANCE state\n");
        if (state_entry_time == 0)
        {
            state_entry_time = now;
            printf("[AVOIDANCE] Making avoidance decision...\n");
            decide_avoidance_direction();

            pid_reset(&heading_pid);

            // Get current heading using available function
            float current_heading = imu_get_yaw();
            initial_heading = current_heading;

            if (avoid_direction < 0)
            {
                // Left avoidance: turn 45° left
                target_heading = initial_heading - 45.0f;
                // Normalize to 0-360 range
                if (target_heading < 0)
                    target_heading += 360.0f;
                printf("[AVOIDANCE] LEFT: Current: %.1f°, Target: %.1f°\n",
                       initial_heading, target_heading);
            }
            else
            {
                // Right avoidance: turn 45° right
                target_heading = initial_heading + 45.0f;
                // Normalize to 0-360 range
                if (target_heading >= 360.0f)
                    target_heading -= 360.0f;
                printf("[AVOIDANCE] RIGHT: Current: %.1f°, Target: %.1f°\n",
                       initial_heading, target_heading);
            }

            // Set PID setpoint
            pid_set_setpoint(&heading_pid, target_heading);

            // Immediately transition to avoiding state
            if (avoid_direction < 0)
            {
                change_state(AVOIDING_LEFT, now);
            }
            else
            {
                change_state(AVOIDING_RIGHT, now);
            }
        }
        else
        {
            // This shouldn't normally happen, but if it does, force transition
            printf("[AVOIDANCE] Already initialized, forcing transition\n");
            if (avoid_direction < 0)
            {
                change_state(AVOIDING_LEFT, now);
            }
            else
            {
                change_state(AVOIDING_RIGHT, now);
            }
        }
        break;

    case AVOIDING_LEFT:
    case AVOIDING_RIGHT:
        printf("[AVOIDANCE] In AVOIDING state\n");
        if (state_entry_time == 0)
        {
            state_entry_time = now;
            printf("[AVOIDANCE] Starting PID-controlled avoidance\n");

            // Very short backup to create space
            motor_control(LEFT_MOTOR, DIR_BACKWARD, 15);
            motor_control(RIGHT_MOTOR, DIR_BACKWARD, 15);
        }

        // Backup for 200ms
        else if (now - state_entry_time < 200)
        {
            motor_control(LEFT_MOTOR, DIR_BACKWARD, 15);
            motor_control(RIGHT_MOTOR, DIR_BACKWARD, 15);
        }

        // Use PID to turn to target heading
        else
        {
            // Read current heading using available function
            float current_heading = imu_get_yaw();

            // Update PID controller
            float correction = pid_update(&heading_pid, current_heading);

            // Calculate motor speeds using PID correction
            int left_speed = base_speed - (int)correction;
            int right_speed = base_speed + (int)correction;

            // Ensure speeds are within valid range
            left_speed = fmaxf(0, fminf(100, left_speed));
            right_speed = fmaxf(0, fminf(100, right_speed));

            // Apply motor commands
            motor_control(LEFT_MOTOR, DIR_FORWARD, left_speed);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, right_speed);

            // Debug output
            static uint32_t last_debug = 0;
            if (now - last_debug > 300)
            {
                float heading_error = current_heading - target_heading;
                // Normalize error
                if (heading_error > 180.0f)
                    heading_error -= 360.0f;
                if (heading_error < -180.0f)
                    heading_error += 360.0f;

                printf("[AVOIDANCE PID] Cur: %.1f°, Tar: %.1f°, Err: %.1f°, Cor: %.1f, L:%d, R:%d\n",
                       current_heading, target_heading, heading_error, correction, left_speed, right_speed);
                last_debug = now;
            }

            // Check if we've reached target heading (with some tolerance)
            float heading_error = fabs(current_heading - target_heading);
            // Handle 360° wrap-around
            if (heading_error > 180.0f)
                heading_error = 360.0f - heading_error;

            if (heading_error < 8.0f)
            {
                printf("[AVOIDANCE] Reached target heading: %.1f° (error: %.1f°)\n",
                       current_heading, heading_error);
                change_state(RETURNING_TO_LINE, now);
            }

            // Safety timeout
            if (now - state_entry_time > 5000)
            {
                printf("[AVOIDANCE] Timeout - proceeding to return\n");
                change_state(RETURNING_TO_LINE, now);
            }
        }
        break;
    }
}

void return_to_line(uint32_t now)
{
    if (state_entry_time == 0)
    {
        state_entry_time = now;

        // Get current heading for return path using available function
        return_heading = imu_get_yaw(); // Store current heading as return target

        printf("[RETURN] Starting return to line, target heading: %.1f°\n", return_heading);

        // Reset and configure heading PID for return
        pid_reset(&heading_pid);
        pid_set_setpoint(&heading_pid, return_heading);
    }

    int base_speed = BASE_SPEED - 5;

    // Read current heading using available function
    float current_heading = imu_get_yaw();

    // Update PID controller to maintain return heading
    float correction = pid_update(&heading_pid, current_heading);

    // ... rest of the function remains the same
}

// ==================== Line Following with PID ====================
void follow_line()
{
    // Single-sensor line following using LEFT sensor only (GP26/27)
    uint16_t left_val = ir_read_left();
    bool left_on_black = ir_left_on_black();

    // Calculate speed and distance every 100ms
    uint32_t now = time_us_32();
    if (now - last_speed_time > 100000)
    { // 100ms
        int32_t left = motor_get_left_counts();
        int32_t right = motor_get_right_counts();

        // Initialize on first run (avoid huge dt on startup)
        if (last_speed_time == 0)
        {
            last_left_encoder = left;
            last_right_encoder = right;
            last_speed_time = now;
            left_speed_cm_s = 0.0f;
            right_speed_cm_s = 0.0f;
            // Don't return - continue with PID control
        }
        else
        {

            float dt = (now - last_speed_time) / 1000000.0f; // Convert to seconds

            if (dt > 0.01f && dt < 10.0f)
            { // Sanity check: 10ms to 10s (relaxed upper bound)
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
            }
            else
            {
                // dt out of range - reset speed to avoid bad calculations
                left_speed_cm_s = 0.0f;
                right_speed_cm_s = 0.0f;
            }

            // ALWAYS update tracking variables (even if dt was bad)
            last_left_encoder = left;
            last_right_encoder = right;
            last_speed_time = now;

        } // end else (not first run)
    }

    // Calculate line position error using SINGLE sensor (LEFT only)
    // Error ranges from -1.0 (on black) to +1.0 (on white)
    float error = ir_get_error_single();

    // === LINE-LOST DETECTION ===
    // If error is stuck near maximum (±0.90) for too long, the robot is lost
    if (fabsf(error) > LINE_LOST_THRESHOLD)
    {
        if (high_error_start_time == 0)
        {
            high_error_start_time = time_us_32(); // Start timer
        }
        else if ((time_us_32() - high_error_start_time) > (LINE_LOST_TIME_MS * 1000))
        {
            if (!line_lost)
            {
                line_lost = true;
                printf("[LINE LOST] Error stuck at %.2f for %dms\n", error, LINE_LOST_TIME_MS);
                if (mqtt_enabled)
                {
                    mqtt_publish_custom("robot/line/status", "LOST");
                }
            }
        }
    }
    else
    {
        // Error back to normal range - line found again
        if (line_lost)
        {
            printf("[LINE FOUND] Error back to normal: %.2f\n", error);
            if (mqtt_enabled)
            {
                mqtt_publish_custom("robot/line/status", "FOUND");
            }
        }
        high_error_start_time = 0;
        line_lost = false;
    }

    // PID calculation
    line_error_sum += error;
    line_error_sum = fmaxf(-10.0f, fminf(10.0f, line_error_sum)); // Anti-windup

    float derivative = error - line_last_error;
    line_last_error = error;

    float correction = (LINE_KP * error) + (LINE_KI * line_error_sum) + (LINE_KD * derivative);
    correction = fmaxf(-1.0f, fminf(1.0f, correction)); // Clamp to [-1, 1]

    // === RECOVERY BEHAVIOR WHEN LINE LOST ===
    int left_speed, right_speed;
    if (line_lost)
    {
        // When line is lost, reduce speed and use gentler corrections to search
        int search_speed = BASE_SPEED - 10;           // Slower for better control
        float reduced_correction = correction * 0.5f; // Gentler turns

        left_speed = search_speed - (int)(reduced_correction * TURN_REDUCTION);
        right_speed = search_speed + (int)(reduced_correction * TURN_REDUCTION);
    }
    else
    {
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
    if (mqtt_enabled)
    {
        static uint32_t last_pid_publish = 0;
        if (time_us_32() - last_pid_publish > 200000)
        { // 200ms = 5Hz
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

void debug_state_machine(uint32_t now)
{
    static uint32_t last_debug = 0;
    static RobotState last_state = LINE_FOLLOWING;

    if (now - last_debug > 500 || current_state != last_state)
    {
        const char *state_names[] = {
            "LINE_FOLLOWING",     // 0
            "OBSTACLE_DETECTED",  // 1
            "TOO_CLOSE",          // 2
            "DECIDING_AVOIDANCE", // 3
            "AVOIDING_LEFT",      // 4
            "AVOIDING_RIGHT",     // 5
            "RETURNING_TO_LINE"   // 6
        };

        printf("[DEBUG] State: %s (%d), Time: %lums\n",
               state_names[current_state], current_state, now);

        last_debug = now;
        last_state = current_state;
    }
}

int main()
{
    // Initialize
    stdio_init_all();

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

    // Initialize PID controllers
    printf("[Init] Initializing PID controllers...\n");

    // Heading PID for avoidance and return-to-line (target = 0 initially)
    pid_init(&heading_pid, HEADING_KP, HEADING_KI, HEADING_KD, 0.0f);
    pid_set_limits(&heading_pid, -HEADING_OUTPUT_LIMIT, HEADING_OUTPUT_LIMIT);
    printf("[Init] ✓ Heading PID (Avoidance/Return) - Kp:%.1f, Ki:%.3f, Kd:%.1f\n",
           HEADING_KP, HEADING_KI, HEADING_KD);

    // Line following PID (target = 0 for centered on line)
    pid_init(&line_follow_pid, LINE_KP, LINE_KI, LINE_KD, 0.0f);
    pid_set_limits(&line_follow_pid, -LINE_OUTPUT_LIMIT, LINE_OUTPUT_LIMIT);
    printf("[Init] ✓ Line Follow PID - Kp:%.1f, Ki:%.3f, Kd:%.1f\n",
           LINE_KP, LINE_KI, LINE_KD);

    pids_initialized = true;
    printf("[Init] ✓ All PID controllers initialized\n");

    // ultrasonic setup
    ultrasonic_init(&us_sensor, ULTRASONIC_TRIGGER_PIN, ULTRASONIC_ECHO_PIN);
    printf("[Init] ✓ Ultrasonic sensor initialized (min range: %d cm)\n", ULTRASONIC_MIN_CM);
    obstacle_detector_t detector;
    detector_init(&detector);
    last_trigger_ms = to_ms_since_boot(get_absolute_time()) - ULTRASONIC_TRIGGER_INTERVAL_MS;

    // servo setup
    servo_init(SERVO_PIN);
    printf("[Init] ✓ Servo\n");
    servo_set_enabled(false);

    uint32_t loop_count = 0;
    uint32_t obstacle_detected_time = 0;
    bool obstacle_scan_completed = false;

    printf("[MAIN] Starting main loop - State: LINE_FOLLOWING\n");
    printf("[MAIN] PID Control Active - Base Speed: %d\n", BASE_SPEED);

    while (true)
    {
        loop_count++;
        uint32_t now = to_ms_since_boot(get_absolute_time());
        debug_state_machine(now);

        // ALWAYS poll ultrasonic first - this has top priority
        ultrasonic_scan(&detector, now);

        // State machine
        switch (current_state)
        {
        case LINE_FOLLOWING:
            // Normal line following behavior with PID
            if (now - last_line_ms >= LINE_LOOP_MS)
            {
                follow_line();
                last_line_ms = now;
            }
            break;

        case OBSTACLE_DETECTED:
    // ENSURE MOTORS ARE STOPPED - this runs every loop iteration
    motor_control(LEFT_MOTOR, DIR_FORWARD, 0);
    motor_control(RIGHT_MOTOR, DIR_FORWARD, 0);

    if (state_entry_time == 0)
    {
        state_entry_time = now;
        obstacle_detected_time = now;
        printf("[OBSTACLE] Obstacle detected - stopping\n");
        servo_set_enabled(true);
        sleep_ms(100);
        servo_set_angle(SERVO_CENTER_ANGLE);
        sleep_ms(500);
    }

    // RE-EVALUATE OBSTACLE - Check if it's still there
    static uint32_t last_reevaluate = 0;
    if (now - last_reevaluate > 300) { // Check every 300ms
        last_reevaluate = now;
        
        if (!is_obstacle_still_present(&detector, now)) {
            printf("[OBSTACLE] Obstacle cleared during detection phase, resuming line following\n");
            change_state(LINE_FOLLOWING, now);
            obstacle_scan_completed = false;
            servo_set_enabled(false);
            break;
        }
    }

    // SAFETY TIMEOUT - If stuck in this state for too long
    if (now - state_entry_time > 5000) { // 5 second timeout
        printf("[OBSTACLE] Timeout in OBSTACLE_DETECTED state, forcing to line following\n");
        change_state(LINE_FOLLOWING, now);
        obstacle_scan_completed = false;
        servo_set_enabled(false);
        break;
    }

    if (now - state_entry_time > 1000 && !obstacle_scan_completed)
    {
        printf("[OBSTACLE] Starting obstacle scan...\n");
        perform_obstacle_scan();
        obstacle_scan_completed = true;
        printf("[OBSTACLE] Scan complete, moving to DECIDING_AVOIDANCE\n");
        change_state(DECIDING_AVOIDANCE, now);
    }
    break;

        case DECIDING_AVOIDANCE:
        case AVOIDING_LEFT:
        case AVOIDING_RIGHT:
            // Motors controlled by execute_avoidance function
            execute_avoidance(now);

            // Emergency timeout - if stuck in DECIDING_AVOIDANCE for too long
            if (current_state == DECIDING_AVOIDANCE && now - state_entry_time > 3000)
            {
                printf("[EMERGENCY] Stuck in DECIDING_AVOIDANCE for 3s, forcing to AVOIDING_RIGHT\n");
                avoid_direction = 1.0f; // Default to right
                change_state(AVOIDING_RIGHT, now);
            }
            break;

        case RETURNING_TO_LINE:
            return_to_line(now);
            break;

        case TOO_CLOSE:
            // ENSURE MOTORS ARE STOPPED - this runs every loop iteration
            motor_control(LEFT_MOTOR, DIR_FORWARD, 0);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, 0);

            if (state_entry_time == 0)
            {
                state_entry_time = now;
                printf("[TOO_CLOSE] EMERGENCY STOP - Obstacle too close!\n");
            }
            // Check if obstacle moved away
            if (now - state_entry_time > 1000)
            {
                uint32_t safe_distance;
                ultrasonic_start(&us_sensor);
                us_measurement_pending = true;

                uint32_t measure_start = now;
                bool got_measurement = false;
                float current_distance_cm = 0.0f;

                while (to_ms_since_boot(get_absolute_time()) - measure_start < 100)
                {
                    if (ultrasonic_read_nonblocking(&us_sensor, &safe_distance))
                    {
                        current_distance_cm = (float)safe_distance;
                        got_measurement = true;
                        break;
                    }
                    sleep_ms(1);
                }

                if (got_measurement && is_reading_valid(current_distance_cm))
                {
                    obstacle_status_t status = detector_evaluate(&detector, current_distance_cm);

                    if (!status.obstacle_too_close && current_distance_cm > ULTRASONIC_MIN_CM + 10.0f)
                    {
                        printf("[TOO_CLOSE] Safe distance restored (%.1f cm)\n", current_distance_cm);

                        if (status.obstacle_detected)
                        {
                            state_entry_time = now;
                            change_state(OBSTACLE_DETECTED, now);
                        }
                        else
                        {
                            change_state(LINE_FOLLOWING, now);
                            state_entry_time = now;
                        }
                    }
                }
            }
            break;
        }

        // Small delay to prevent overwhelming the CPU
        sleep_ms(10);
    }

    return 0;
}
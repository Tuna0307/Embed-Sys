// main.c
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/adc.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <float.h>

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
void gpio_callback(uint gpio, uint32_t events)
{
    // Handle encoder interrupts (GP5, GP17) - Left encoder A/B on GP11/GP12, Right on GP16/GP17
    // Note: motor_module uses GP5 and GP17 for encoder channels
    if (gpio == 5 || gpio == 17)
    {
        encoder_callback_internal(gpio, events);
    }
}

// ==================== Configuration ====================

// Hardware pins - SINGLE SENSOR LINE FOLLOWING
// LEFT IR SENSOR (GP26/27) = Line Following ONLY
#define LEFT_IR_PIN 26    // GP26 (ADC0) - Analog for PID line following
#define LEFT_IR_DO_PIN 27 // GP27 (GPIO) - Digital output from left sensor
// RIGHT IR SENSOR (GP28/7) = Barcode Detection ONLY
#define RIGHT_IR_PIN 28   // GP28 (ADC2) - Analog (unused for now)
#define RIGHT_IR_DO_PIN 7 // GP7 (GPIO) - Digital output for barcode edge detection
// IMU (GY-511 / LSM303DLHC) is wired to GP2 (SDA) and GP3 (SCL)
// Pins are configured inside imu_setup() via shared/imu_module.c

#define IMU_SDA_PIN 2
#define IMU_SCL_PIN 3

#define SCAN_POINTS 9
static const float SCAN_ANGLES[SCAN_POINTS] = {
    45.0f,
    56.25f,
    67.5f,
    78.75f,
    90.0f,
    101.25f,
    112.5f,
    123.75f,
    135.0f};

// Line following parameters
#define BASE_SPEED 25
#define TURN_REDUCTION 20

// Line-lost detection
#define LINE_LOST_THRESHOLD 0.90f // Error stuck near max for this long = line lost
#define LINE_LOST_TIME_MS 500     // Time threshold for declaring line lost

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
#define MAX_MEASURE_ATTEMPTS 4       // number of retries per angle
#define MEASURE_TIMEOUT_MS 100       // timeout per attempt
#define MAX_OBJECT_DISTANCE_CM 40.0f // reject false close echoes
#define MIN_EDGE_CONSEC 2            // require 2 consecutive hits

#define SAFE_RESUME_DISTANCE_CM 35.0f // Path must be clear beyond this distance to resume
#define PATH_RECHECK_INTERVAL_MS 2000 // Check if path is clear every 2 seconds while stopped

// Servo configuration
#define SERVO_PIN 15
#define SERVO_CENTER_ANGLE 90.0f
#define SERVO_SETTLE_MS 200

// Encoder and wheel parameters for distance/speed calculation
#define ENCODER_TICKS_PER_REV 20 // Encoder ticks per wheel revolution
#define WHEEL_DIAMETER_CM 6.5f   // Wheel diameter in cm

typedef enum
{
    LINE_FOLLOWING,
    OBSTACLE_DETECTED,
    TOO_CLOSE,
    DECIDING_AVOIDANCE,
    AVOIDING,
    RETURNING_TO_LINE
} RobotState;

// ==================== Global Variables ====================
static bool mqtt_enabled = false; // Track if MQTT is available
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
static uint32_t last_path_check_ms = 0; // For periodic obstacle re-checking

// obstacle avoidance globals
static float obstacle_center_angle = 0.0f;
static float obstacle_width_cm = 0.0f;
static float avoid_direction = 1.0f; // +1 for right, -1 for left
static uint32_t avoid_start_time = 0;
static float return_heading = 0.0f;
static float return_start_dist = 0.0f;
static float turn_target_yaw = 0.0f;
/* indices filled by compute_obstacle_width() */
static int obstacle_left_idx = -1;
static int obstacle_right_idx = -1;
/* ------------ PI state for TURN_PHASE_2 ------------ */
static float integ_p2 = 0.0f;   // integral term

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
    if (threshold < 30.0f)
        threshold = 30.0f;

    return threshold;
}

// Check if forward path is clear (returns true if safe to resume)
static bool is_path_clear(void)
{
    // Take 3 measurements and require at least 2 to be clear for confidence
    int clear_count = 0;
    int valid_count = 0;

    for (int i = 0; i < 3; i++)
    {
        // Keep MQTT alive during measurements
        if (mqtt_enabled)
        {
            mqtt_loop();
        }

        uint32_t measured = ultrasonic_get_distance_cm_blocking(&us_sensor);

        if (measured != (uint32_t)-1)
        {
            valid_count++;
            if (measured >= SAFE_RESUME_DISTANCE_CM)
            {
                clear_count++;
            }
        }
        else
        {
            // Timeout = no obstacle detected = path clear
            clear_count++;
            valid_count++;
        }

        if (i < 2)
        {
            sleep_ms(50); // Small delay between measurements
            // Keep MQTT alive during delay
            if (mqtt_enabled)
            {
                mqtt_loop();
            }
        }
    }

    // Path is clear if at least 2 out of 3 measurements show clear path
    bool is_clear = (clear_count >= 2);

    if (is_clear)
    {
        printf("[Path Check] ✓ Path is CLEAR (%d/%d measurements > %.0f cm)\n",
               clear_count, valid_count, SAFE_RESUME_DISTANCE_CM);
    }
    else
    {
        printf("[Path Check] ✗ Path still BLOCKED (%d/%d measurements too close)\n",
               valid_count - clear_count, valid_count);
        // call avoidance routine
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

        if (is_reading_valid(d) &&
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

    obstacle_left_idx = left_idx;
    obstacle_right_idx = right_idx;

    // No usable object cluster
    if (left_idx == -1 || right_idx == -1 || right_idx <= left_idx)
    {
        printf("[Scan] No valid object cluster found.\n");
        if (mqtt_enabled)
        {
            mqtt_publish_custom("robot/obstacle/scan", "No object detected");
        }
        return;
    }

    float angle_left = SCAN_ANGLES[left_idx];
    float angle_right = SCAN_ANGLES[right_idx];
    float angle_span = fabsf(angle_right - angle_left);

    // --- Median distance across cluster ---
    float cluster[SCAN_POINTS];
    int cluster_n = 0;

    for (int i = left_idx; i <= right_idx; i++)
        if (is_reading_valid(scan_distances_cm[i]))
            cluster[cluster_n++] = scan_distances_cm[i];

    float d_center = (cluster_n > 0) ? median_of(cluster, cluster_n) : 0.0f;

    if (d_center <= 0)
    {
        printf("[Scan] Bad center distance.\n");
        if (mqtt_enabled)
        {
            mqtt_publish_custom("robot/obstacle/scan", "Invalid center distance measurement");
        }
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
        if (mqtt_enabled)
        {
            mqtt_publish_custom("robot/obstacle/scan", "Invalid width calculation");
        }
        return;
    }

    obstacle_center_angle = (angle_left + angle_right) * 0.5f;
    obstacle_width_cm = width;

    printf("\n====== WIDTH ESTIMATION ======\n");
    printf("Object edges: %.1f° to %.1f°\n", angle_left, angle_right);
    printf("Angle span: %.1f°\n", angle_span);
    printf("Center distance (median): %.1f cm\n", d_center);
    printf("Cluster size: %d points\n", cluster_n);
    printf("Estimated width: %.1f cm\n", width);
    printf("================================\n\n");

    // ------------------------------
    // 📡 Report and log results via MQTT
    // ------------------------------
    if (mqtt_enabled)
    {
        char msg[128];
        snprintf(msg, sizeof(msg),
                 "Object detected between %.1f°–%.1f° relative to robot",
                 angle_left, angle_right);
        mqtt_publish_custom("robot/obstacle/scan", msg);

        snprintf(msg, sizeof(msg), "Center distance: %.1f cm", d_center);
        mqtt_publish_custom("robot/obstacle/scan", msg);

        snprintf(msg, sizeof(msg), "Angle span: %.1f°", angle_span);
        mqtt_publish_custom("robot/obstacle/scan", msg);

        snprintf(msg, sizeof(msg), "Estimated width: %.1f cm", width);
        mqtt_publish_custom("robot/obstacle/scan", msg);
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
        if (mqtt_enabled)
        {
            mqtt_loop();
        }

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

                    if (is_reading_valid(m) && m < MAX_OBJECT_DISTANCE_CM)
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

        // Keep MQTT alive after each measurement
        if (mqtt_enabled)
        {
            mqtt_loop();
        }
    }

    // Return servo to center and WAIT for it to physically move
    printf("[Scan] Returning servo to center (%.1f°)...\n", SERVO_CENTER_ANGLE);
    servo_set_angle(SERVO_CENTER_ANGLE);
    sleep_ms(SERVO_SETTLE_MS); // CRITICAL: Let servo move before disabling!

    // Keep MQTT alive
    if (mqtt_enabled)
    {
        mqtt_loop();
    }

    scan_complete = true;
    printf("[Scan] Scan complete\n");

    // Now compute width with improved algorithm
    compute_obstacle_width();
}

void decide_avoidance_direction(void)
{
    /* ---- 1.  primary cue: where is the obstacle? ---- */
    float obs_centre = obstacle_center_angle; // 45 … 135 °
    float straight_thresh = 5.0f;             // °

    /* ---- 2.  secondary cue: how much room on each side? ---- */
    float left_space = scan_distances_cm[0];                // 45 °
    float right_space = scan_distances_cm[SCAN_POINTS - 1]; // 135 °

    /* treat “no echo” as wide open */
    if (left_space < 0.0f)
        left_space = 999.0f;
    if (right_space < 0.0f)
        right_space = 999.0f;

    printf("[DECISION] Obstacle centre: %.1f°,  Left space: %.1f cm,  Right space: %.1f cm\n",
           obs_centre, left_space, right_space);

    /* ---- 3.  decision ---- */
    if (obs_centre < 90.0f - straight_thresh) // obstacle clearly left
    {
        avoid_direction = -1.0f; // go right
        printf("[DECISION] Avoiding RIGHT (obstacle is on the left)\n");
    }
    else if (obs_centre > 90.0f + straight_thresh) // obstacle clearly right
    {
        avoid_direction = 1.0f; // go left
        printf("[DECISION] Avoiding LEFT (obstacle is on the right)\n");
    }
    else // nearly centred -> use free space
    {
        if (left_space > right_space && left_space > 30.0f)
        {
            avoid_direction = -1.0f;
            printf("[DECISION] Avoiding LEFT (more space: %.1f cm)\n", left_space);
        }
        else if (right_space > 30.0f)
        {
            avoid_direction = 1.0f;
            printf("[DECISION] Avoiding RIGHT (more space: %.1f cm)\n", right_space);
        }
        else // both sides tight – default to right
        {
            avoid_direction = 1.0f;
            printf("[DECISION] Defaulting RIGHT (centred obstacle, both sides tight)\n");
        }
    }

    /* ---- 4.  store heading for return leg ---- */
    return_heading = imu_get_yaw();
    printf("[DECISION] Stored return heading: %.1f°\n", return_heading);
}

void execute_turn(uint32_t now)
{
    static enum {
        TURN_PHASE_1, // Initial turn to face object edge
        MOVE_FORWARD, // Move straight past obstacle
        TURN_PHASE_2  // Turn back to original heading
    } turn_phase = TURN_PHASE_1;

    static float initial_yaw = 0.0f;
    static float target_distance = 0.0f;
    static float distance_start = 0.0f;
    static bool initialized = false;

    // Initialize on first call in this state
    if (!initialized)
    {
        initial_yaw = imu_get_yaw();
        float turn_angle = avoid_direction * 45.0f; // Turn 45 degrees
        turn_target_yaw = initial_yaw + turn_angle;

        // Normalize target yaw to 0-360 range
        while (turn_target_yaw >= 360.0f)
            turn_target_yaw -= 360.0f;
        while (turn_target_yaw < 0.0f)
            turn_target_yaw += 360.0f;

        target_distance = obstacle_width_cm + 5.0f + 45.0f; // Add 5cm margin
        distance_start = total_distance_cm;

        printf("[TURN] Initialized - Turning %.1f° from %.1f° to %.1f°\n",
               turn_angle, initial_yaw, turn_target_yaw);
        printf("[TURN] Will then move forward %.1fcm\n", target_distance);

        initialized = true;
        return; // Return immediately to let main loop continue
    }

    switch (turn_phase)
    {
    case TURN_PHASE_1:
    {
        /* ----- target calculation (runs once) ----- */
        static bool phase1_target_set = false;
        if (!phase1_target_set)
        {
            float edge_angle_scan = (avoid_direction > 0)
                                        ? SCAN_ANGLES[obstacle_right_idx]
                                        : SCAN_ANGLES[obstacle_left_idx];

            /* raw target with 20 ° buffer */
            float sensor_target = edge_angle_scan + avoid_direction * 20.0f;
            if (sensor_target > 145.0f)
                sensor_target = 145.0f;
            if (sensor_target < 25.0f)
                sensor_target = 25.0f;

            /* convert to robot yaw */
            float initial_yaw = imu_get_yaw();
            float raw_yaw_delta = sensor_target - 90.0f; // degrees to turn

            /* ---- enforce 50 ° minimum ---- */
            if (fabsf(raw_yaw_delta) < 50.0f)
            {
                raw_yaw_delta = (avoid_direction > 0) ? 50.0f : -50.0f;
            }
            turn_target_yaw = initial_yaw + raw_yaw_delta;

            /* normalise 0 … 360 */
            while (turn_target_yaw >= 360.0f)
                turn_target_yaw -= 360.0f;
            while (turn_target_yaw < 0.0f)
                turn_target_yaw += 360.0f;

            printf("[TURN] Phase-1 target yaw %.1f° (min 45 ° enforced)\n",
                   turn_target_yaw);
            phase1_target_set = true;
        }
        /* ------------------------------------------ */

        float current_yaw = imu_get_yaw();
        float yaw_error = turn_target_yaw - current_yaw;

        /* shortest circle */
        while (yaw_error > 180.0f)
            yaw_error -= 360.0f;
        while (yaw_error < -180.0f)
            yaw_error += 360.0f;

        /* ---- finish when inside 8 ° ---- */
        if (fabsf(yaw_error) < 8.0f)
        {
            printf("[TURN] Phase 1 complete - Current: %.1f°, Target: %.1f°\n",
                   current_yaw, turn_target_yaw);
            motor_stop_all();
            sleep_ms(100);
            turn_phase = MOVE_FORWARD;
            return;
        }

        /* ---- identical proportional speed ---- */
        /* ---------- PI + dead-band controller ---------- */
        static float integ = 0.0f;   // integral accumulator
        const float Kp = 2.5f;       // proportional  (tune up/down)
        const float Ki = 0.8f;       // integral      (tune 0-1)
        const float I_limit = 30.0f; // anti-wind-up
        const float dead = 3.0f;     // degrees

        if (fabsf(yaw_error) <= dead)
        { // inside dead-band
            motor_stop_all();
            return;
        }

        /* integral term with anti-wind-up */
        integ += yaw_error;
        if (integ > I_limit)
            integ = I_limit;
        if (integ < -I_limit)
            integ = -I_limit;

        /* PI output */
        int speed_f = (int)(Kp * fabsf(yaw_error) + Ki * fabsf(integ));
        if (speed_f < 8)
            speed_f = 8; // minimum pivot speed
        if (speed_f > BASE_SPEED)
            speed_f = BASE_SPEED;

        /* final creep once very close */
        if (fabsf(yaw_error) < 5.0f)
            speed_f = 3;

        /* turn direction */
        if (yaw_error > 0)
        { /* right */
            motor_control(LEFT_MOTOR, DIR_FORWARD, speed_f);
            motor_control(RIGHT_MOTOR, DIR_BACKWARD, speed_f);
        }
        else
        { /* left */
            motor_control(LEFT_MOTOR, DIR_BACKWARD, speed_f);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, speed_f);
        }

        /* rate-limited debug */
        static uint32_t last_turn_print = 0;
        if (now - last_turn_print > 200)
        {
            printf("[TURN] Turning: %.1f° → %.1f° (error: %.1f°, speed: %d)\n",
                   current_yaw, turn_target_yaw, yaw_error, speed_f);
            last_turn_print = now;
        }
        break;
    }

    case MOVE_FORWARD:
    {
        /* ---------- first-call set-up ----------------------------------- */
        static uint32_t start_time_fwd = 0;
        static int32_t start_left_fwd, start_right_fwd;
        static bool fwd_init_done = false;

        if (!fwd_init_done)
        {
            start_time_fwd = time_us_32();
            start_left_fwd = motor_get_left_counts();
            start_right_fwd = motor_get_right_counts();
            fwd_init_done = true;
            printf("[FORWARD] Target %.1f cm  (width + 5 cm margin)\n",
                   target_distance);
        }

        /* ---------- your existing 100-ms speed block -------------------- */
        static uint32_t last_speed_calc_time = 0;
        int32_t last_left_count = start_left_fwd;
        int32_t last_right_count = start_right_fwd;
        uint32_t now = time_us_32();

        if (now - last_speed_calc_time > 100000)
        {
            float dt = (now - last_speed_calc_time) / 1000000.0f;

            int32_t left_count = motor_get_left_counts();
            int32_t right_count = motor_get_right_counts();

            int32_t left_ticks = left_count - last_left_count;
            int32_t right_ticks = right_count - last_right_count;

            last_left_count = left_count;
            last_right_count = right_count;
            last_speed_calc_time = now;

            float wheel_circumference = M_PI * WHEEL_DIAMETER_CM;
            float left_dist = (left_ticks / (float)ENCODER_TICKS_PER_REV) * wheel_circumference;
            float right_dist = (right_ticks / (float)ENCODER_TICKS_PER_REV) * wheel_circumference;

            left_speed_cm_s = left_dist / dt;
            right_speed_cm_s = right_dist / dt;

            total_distance_cm += (left_dist + right_dist) / 2.0f;
        }

        /* ---------- distance travelled since start of MOVE_FORWARD ------ */
        int32_t left_tot = motor_get_left_counts() - start_left_fwd;
        int32_t right_tot = motor_get_right_counts() - start_right_fwd;

        float left_cm = (left_tot / (float)ENCODER_TICKS_PER_REV) * (M_PI * WHEEL_DIAMETER_CM);
        float right_cm = (right_tot / (float)ENCODER_TICKS_PER_REV) * (M_PI * WHEEL_DIAMETER_CM);

        float avg_cm = (left_cm + right_cm) * 0.5f;
        float error_cm = target_distance - avg_cm; // distance still to go

        /* ---------------- finished ? ------------------------------------ */
        if (error_cm <= 1.0f)
        { // 1 cm tolerance
            motor_stop_all();
            printf("[FORWARD] Finished  %.1f cm  (avg %.1f cm)\n",
                   target_distance, avg_cm);
            turn_phase = TURN_PHASE_2;
            sleep_ms(100);
            return;
        }

        /* ---------------- straight-line helper -------------------------- */
        float drift_error = left_cm - right_cm;  // +ve = drifting right
        int base_speed = 25;                     // cm/s cruise
        int p_drill = (int)(drift_error * 3.0f); // simple P
        int left_spd = base_speed - p_drill;
        int right_spd = base_speed + p_drill;
        /* clamp */
        if (left_spd < 0)
            left_spd = 0;
        if (right_spd < 0)
            right_spd = 0;
        if (left_spd > BASE_SPEED)
            left_spd = BASE_SPEED;
        if (right_spd > BASE_SPEED)
            right_spd = BASE_SPEED;

        motor_control(LEFT_MOTOR, DIR_FORWARD, left_spd);
        motor_control(RIGHT_MOTOR, DIR_FORWARD, right_spd);

        /* --------------- rate-limited debug ---------------------------- */
        static uint32_t last_p = 0;
        if (now - last_p > 200)
        {
            printf("[FORWARD] %.1f/%.1f cm  L spd %d  R spd %d\n",
                   avg_cm, target_distance, left_spd, right_spd);
            last_p = now;
        }
        break;
    }
    case TURN_PHASE_2: {
        /* Turn back toward original heading to find the line */
        static bool phase2_target_set = false;
        if (!phase2_target_set) {
            /* Calculate return angle - opposite of phase 1 turn */
            float return_angle = avoid_direction * -30.0f; // Turn back more than we went out
            turn_target_yaw = return_heading + return_angle;
            
            /* Normalize target yaw to 0-360 range */
            while (turn_target_yaw >= 360.0f) turn_target_yaw -= 360.0f;
            while (turn_target_yaw < 0.0f) turn_target_yaw += 360.0f;
            
            printf("[TURN] Phase-2 target yaw %.1f° (returning toward line)\n", turn_target_yaw);
            phase2_target_set = true;
            integ_p2 = 0.0f; // Reset integral term for phase 2
        }

        float current_yaw = imu_get_yaw();
        float yaw_error = turn_target_yaw - current_yaw;

        /* shortest circle */
        while (yaw_error > 180.0f)
            yaw_error -= 360.0f;
        while (yaw_error < -180.0f)
            yaw_error += 360.0f;

        /* ---- finish when inside 8 ° ---- */
        if (fabsf(yaw_error) < 8.0f)
        {
            printf("[TURN] Phase 2 complete - Current: %.1f°, Target: %.1f°\n",
                   current_yaw, turn_target_yaw);
            motor_stop_all();
            sleep_ms(100);
            
            /* Transition to line searching mode */
            change_state(RETURNING_TO_LINE, now);
            
            /* Reset static variables for next avoidance maneuver */
            initialized = false;
            phase2_target_set = false;
            turn_phase = TURN_PHASE_1;
            return;
        }

        /* ---------- PI + dead-band controller ---------- */
        const float Kp = 2.5f;       // proportional  (tune up/down)
        const float Ki = 0.8f;       // integral      (tune 0-1)
        const float I_limit = 30.0f; // anti-wind-up
        const float dead = 3.0f;     // degrees

        if (fabsf(yaw_error) <= dead)
        { // inside dead-band
            motor_stop_all();
            return;
        }

        /* integral term with anti-wind-up */
        integ_p2 += yaw_error;
        if (integ_p2 > I_limit)
            integ_p2 = I_limit;
        if (integ_p2 < -I_limit)
            integ_p2 = -I_limit;

        /* PI output */
        int speed_p2 = (int)(Kp * fabsf(yaw_error) + Ki * fabsf(integ_p2));
        if (speed_p2 < 8)
            speed_p2 = 8; // minimum pivot speed
        if (speed_p2 > BASE_SPEED)
            speed_p2 = BASE_SPEED;

        /* final creep once very close */
        if (fabsf(yaw_error) < 5.0f)
            speed_p2 = 3;

        /* turn direction */
        if (yaw_error > 0)
        { /* right */
            motor_control(LEFT_MOTOR, DIR_FORWARD, speed_p2);
            motor_control(RIGHT_MOTOR, DIR_BACKWARD, speed_p2);
        }
        else
        { /* left */
            motor_control(LEFT_MOTOR, DIR_BACKWARD, speed_p2);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, speed_p2);
        }

        /* rate-limited debug */
        static uint32_t last_turn2_print = 0;
        if (now - last_turn2_print > 200)
        {
            printf("[TURN-P2] Turning: %.1f° → %.1f° (error: %.1f°, speed: %d)\n",
                   current_yaw, turn_target_yaw, yaw_error, speed_p2);
            last_turn2_print = now;
        }
        break;
    }
    }
}

void return_to_line(uint32_t now)
{
    static bool search_initialized = false;
    static uint32_t search_start_time = 0;
    static uint32_t last_line_check = 0;
    static bool moving_forward = true;
    
    const uint32_t LINE_CHECK_INTERVAL_MS = 50;  // Check for line every 50ms
    const uint32_t MAX_SEARCH_TIME_MS = 5000;    // Max 5 seconds to find line
    const int SEARCH_SPEED = 15;                 // Slow speed for careful searching
    
    // Initialize search on first entry
    if (!search_initialized) {
        printf("[Return] Starting line search...\n");
        search_start_time = now;
        last_line_check = now;
        moving_forward = true;
        search_initialized = true;
        
        if (mqtt_enabled) {
            mqtt_publish_custom("robot/line/search", "Starting line search");
        }
    }
    
    // Check for timeout
    if (now - search_start_time > MAX_SEARCH_TIME_MS) {
        printf("[Return] ⚠ Line search timeout - resuming normal following\n");
        if (mqtt_enabled) {
            mqtt_publish_custom("robot/line/search", "Timeout - resuming normal following");
        }
        search_initialized = false;
        change_state(LINE_FOLLOWING, now);
        return;
    }
    
    // Check for line periodically
    if (now - last_line_check >= LINE_CHECK_INTERVAL_MS) {
        last_line_check = now;
        
        // Read IR sensor to check if we're on or near the line
        float error = ir_get_error_single();
        bool left_on_black = ir_left_on_black();
        
        // Line found if error is reasonable or sensor detects black
        if (fabsf(error) < 0.7f || left_on_black) {
            printf("[Return] ✓ Line found! Error: %.2f, On black: %d\n", error, left_on_black ? 1 : 0);
            if (mqtt_enabled) {
                mqtt_publish_custom("robot/line/search", "Line found - resuming following");
            }
            
            // Stop and transition to normal line following
            motor_stop_all();
            sleep_ms(100);
            search_initialized = false;
            change_state(LINE_FOLLOWING, now);
            return;
        }
    }
    
    // Move forward slowly while searching for the line
    if (moving_forward) {
        motor_control(LEFT_MOTOR, DIR_FORWARD, SEARCH_SPEED);
        motor_control(RIGHT_MOTOR, DIR_FORWARD, SEARCH_SPEED);
        
        // Rate-limited debug output
        static uint32_t last_search_print = 0;
        if (now - last_search_print > 500) {
            float error = ir_get_error_single();
            printf("[Return] Searching... Error: %.2f, Time: %lums\n", 
                   error, now - search_start_time);
            last_search_print = now;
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

        if (mqtt_enabled)
        {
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
        if (mqtt_enabled)
        {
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
    if (mqtt_enabled)
    {
        snprintf(msg, sizeof(msg), "Reversing... %lums", now - reverse_start_time);
        mqtt_publish_custom("robot/obstacle/reversing", msg);
    }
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

// ==================== Telemetry ====================
void publish_telemetry()
{
    if (!mqtt_enabled)
        return; // Skip if MQTT not available

    uint32_t now = time_us_32();
    if (now - last_telemetry_time < TELEMETRY_INTERVAL_MS * 1000)
    {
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

int main()
{
    // Initialize
    stdio_init_all();
    // sleep_ms(2000);  // Wait for USB serial

    printf("\n========================================\n");
    printf("Demo 3: Obstacle Detection\n");
    printf("        + Avoidance + Telemetry\n");
    printf("========================================\n");
    printf("[Config] LEFT sensor (GP26/27) = Line Following\n");
    printf("[Config] RIGHT sensor (GP28/7) = Barcode Detection\n");

    // Initialize WiFi and MQTT (optional - robot works without it!)
    // mqtt_enabled = mqtt_init(); // Set global variable

    if (!mqtt_enabled)
    {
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
    sleep_ms(SERVO_SETTLE_MS); // Let servo physically move to 90° before disabling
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
            if (current_state != LINE_FOLLOWING)
            {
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
                if (mqtt_enabled)
                {
                    snprintf(msg, sizeof(msg), "Obstacle detected at %lums - STOPPED", now);
                    mqtt_publish_custom("robot/obstacle/detected", msg);
                }

                // Enable servo and perform scan
                servo_set_enabled(true);
                sleep_ms(100); // Let servo power stabilize

                // Keep MQTT alive during servo stabilization
                if (mqtt_enabled)
                {
                    mqtt_loop();
                }

                perform_obstacle_scan();

                // Servo is already back at 90° center position after scan
                // Now check if forward path is clear
                printf("[Obstacle] Checking if forward path is clear...\n");
                sleep_ms(200); // Let servo fully settle at center

                // Keep MQTT alive during settle period
                if (mqtt_enabled)
                {
                    mqtt_loop();
                }

                if (is_path_clear())
                {
                    // Path is clear! Resume line following immediately
                    printf("[Obstacle] ✓ Path clear after scan - resuming line following!\n");
                    if (mqtt_enabled)
                    {
                        mqtt_publish_custom("robot/obstacle/status", "Path clear - resuming line following");
                    }

                    // Disable servo to save power
                    servo_set_enabled(false);

                    // Reset detector state for next obstacle
                    detector_init(&detector);

                    // Transition back to line following
                    change_state(LINE_FOLLOWING, now);
                }
                else
                {
                    // Path still blocked - stay stopped and keep checking
                    printf("[Obstacle] ✗ Path still blocked - waiting for obstacle to be removed\n");
                    printf("[Obstacle] Will recheck every %d seconds...\n", PATH_RECHECK_INTERVAL_MS / 1000);
                    if (mqtt_enabled)
                    {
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
                    sleep_ms(200); // Let servo stabilize

                    // Keep MQTT alive during servo stabilization
                    if (mqtt_enabled)
                    {
                        mqtt_loop();
                    }

                    if (is_path_clear())
                    {
                        // Path is now clear! Resume
                        printf("[Obstacle] ✓ Obstacle removed - resuming line following!\n");
                        if (mqtt_enabled)
                        {
                            mqtt_publish_custom("robot/obstacle/status", "Obstacle removed - resuming");
                        }

                        // Disable servo
                        servo_set_enabled(false);

                        // Reset detector state
                        detector_init(&detector);

                        // Transition back to line following
                        change_state(LINE_FOLLOWING, now);
                    }
                    else
                    {
                        // Still blocked
                        printf("[Obstacle] ✗ Still blocked - continuing to wait...\n");
                        servo_set_enabled(false); // Save power
                        change_state(DECIDING_AVOIDANCE, now);
                    }
                }
            }
            // Robot remains stopped while in this state
            break;
        case DECIDING_AVOIDANCE:
            // Decide avoidance direction based on last scan data
            // First time entering this state - perform decision once
            if (state_entry_time == 0)
            {
                state_entry_time = now;
                decide_avoidance_direction();
                change_state(AVOIDING, now);
            }
            break;

        case AVOIDING:
            if (state_entry_time == 0)
            {
                state_entry_time = now;
                // Don't call execute_turn here - let it initialize on first call
            }
            execute_turn(now); // Call every iteration while in AVOIDING state
            break;
        case RETURNING_TO_LINE:
            // Call return_to_line every iteration to actively search for the line
            return_to_line(now);
            break;
        }
        // Publish telemetry data (runs in all states)
        publish_telemetry();

        // MQTT maintenance (if enabled)
        if (mqtt_enabled)
        {
            mqtt_loop();
        }

        // Rate limit to 100Hz (like demo2)
        sleep_ms(10);
    }

    return 0;
}

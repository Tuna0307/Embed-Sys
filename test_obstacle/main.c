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
static const float SCAN_ANGLES[SCAN_POINTS] = {
    45.0f,
    56.25f,
    67.5f,
    78.75f,
    90.0f,
    101.25f,
    112.5f,
    123.75f,
    135.0f
};

// Line following parameters
#define BASE_SPEED 20
#define TURN_REDUCTION 20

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
#define MAX_MEASURE_ATTEMPTS 3     // number of retries per angle
#define MEASURE_TIMEOUT_MS   100   // timeout per attempt
#define MAX_OBJECT_DISTANCE_CM 40.0f   // reject false close echoes
#define MIN_EDGE_CONSEC        2       // require 2 consecutive hits

// turning parameters
#define BASE_TURN_MS 200
#define BASE_FORWARD_MS 800
#define BASE_RETURN_MS 250

// ==================== Avoidance Path Types ====================
typedef struct
{
    bool valid;
    float direction; // -1.0 for left, 1.0 for right
    char side[8];    // "LEFT" or "RIGHT"
    uint32_t turn_ms;
    uint32_t forward_ms;
    uint32_t return_ms;
} avoid_path_t;

typedef enum
{
    LINE_FOLLOWING,
    OBSTACLE_DETECTED,
    TOO_CLOSE,
    SCANNING,
    AVOIDING,
    RETURNING_TO_LINE
} RobotState;

// ==================== Global Variables ====================
static bool mqtt_enabled = false;
RobotState current_state = LINE_FOLLOWING;
static uint32_t state_entry_time = 0;

// PID state
static float line_error_sum = 0.0f;
static float line_last_error = 0.0f;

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

// Track if we're in the middle of avoidance
static bool avoidance_in_progress = false;
static avoid_path_t current_path;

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
    if (n <= 0) return -1.0f;

    float tmp[16];
    for (int i = 0; i < n; i++) tmp[i] = arr[i];

    // Sort small array
    for (int i = 0; i < n - 1; i++)
        for (int j = i + 1; j < n; j++)
            if (tmp[i] > tmp[j]) {
                float t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t;
            }

    // Median
    return (n & 1) ? tmp[n/2]
                   : 0.5f * (tmp[n/2 - 1] + tmp[n/2]);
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
    if (threshold < 15.0f) threshold = 15.0f;

    return threshold;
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
void ultrasonic_scan(obstacle_detector_t detector, uint32_t now)
{
    // trigger new measurement if interval elapsed and no measurement pending
    if (!us_measurement_pending && (now - last_trigger_ms) >= ULTRASONIC_TRIGGER_INTERVAL_MS)
    {
        ultrasonic_start(&us_sensor);
        us_measurement_pending = true;
        last_trigger_ms = now;
    }

    // try to read measurement if pending
    if (us_measurement_pending)
    {
        uint32_t measured;
        if (ultrasonic_read_nonblocking(&us_sensor, &measured))
        {
            us_measurement_pending = false;
            float distance_f = (float)measured;
            printf("[MAIN] Raw measurement: %ucm -> %.1fcm\n", measured, distance_f);
            obstacle_status_t status = detector_evaluate(&detector, distance_f);

            if (!is_reading_valid(measured) || !is_valid_distance((measured)))
            {
                printf("Invalid Distance\n");
            }
            else if (status.obstacle_detected)
            {
                if (status.obstacle_too_close)
                {
                    change_state(TOO_CLOSE, now);
                }
                else if (status.confidence >= detector.high_confidence_threshold)
                {
                    change_state(OBSTACLE_DETECTED, now);
                }
                else
                {
                    change_state(LINE_FOLLOWING, now);
                }
            }
            else
            {
                printf("✅ ACTION: PATH CLEAR (%.1fcm)\n", distance_f);
                // Only go to line following if not in a critical state
                if (current_state != TOO_CLOSE)
                {
                    current_state = LINE_FOLLOWING;
                }
            }
        }
    }
}

void compute_obstacle_width(void)
{
    // Auto-detect background (wall) distance
    float background_thresh = compute_background_threshold_auto();
    printf("[Scan] Auto background threshold = %.1f cm\n", background_thresh);

    int left_idx  = -1;
    int right_idx = -1;
    int consec    = 0;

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

    float angle_left  = SCAN_ANGLES[left_idx];
    float angle_right = SCAN_ANGLES[right_idx];
    float angle_span  = fabsf(angle_right - angle_left);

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
}


void perform_obstacle_scan(void)
{
    printf("[Scan] Starting obstacle scan...\n");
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

// handle functions
void handle_too_close(uint32_t now)
{
    sleep_ms(1000);
    change_state(LINE_FOLLOWING, now);
}

int main()
{
    // Initialization
    stdio_init_all();
    sleep_ms(2000);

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

    while (true)
    {
        loop_count++;
        uint32_t now = to_ms_since_boot(get_absolute_time());

        // ALWAYS poll ultrasonic first - this has top priority
        ultrasonic_scan(detector, now);

        if (current_state == TOO_CLOSE)
        {
            // If we were avoiding, stop immediately
            if (avoidance_in_progress)
            {
                printf("[PRIORITY] Aborting avoidance - too close!\n");
                motor_stop_all();
                avoidance_in_progress = false;
            }
            handle_too_close(now);

            continue; // Skip the rest of the loop
        }

        // Only proceed with other states if not in TOO_CLOSE
        switch (current_state)
        {
        case LINE_FOLLOWING:

            break;

        case OBSTACLE_DETECTED:
            // First time entering this state
            if (state_entry_time == 0)
            {
                state_entry_time = now;
                printf("[Obstacle] Starting avoidance sequence\n");
                servo_set_enabled(true);
                perform_obstacle_scan();
            }

            break;

        case RETURNING_TO_LINE:
            printf("[State] RETURNING_TO_LINE\n");
            break;
        }
    }
    return 0;
}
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
#define BASE_SPEED 25
#define TURN_REDUCTION 30

// Line-lost detection
#define LINE_LOST_THRESHOLD 0.90f  // Error stuck near max for this long = line lost
#define LINE_LOST_TIME_MS 500      // Time threshold for declaring line lost

// PID parameters
#define LINE_KP 0.60f
#define LINE_KI 0.0f
#define LINE_KD 0.30f
#define LINE_OUTPUT_LIMIT 12.0f

// Ultrasonic Sensor Configuration
#define ULTRASONIC_TRIGGER_PIN 1
#define ULTRASONIC_ECHO_PIN 0
#define ULTRASONIC_TRIGGER_INTERVAL_MS 100 // how often we trigger new pings
#define OBSTACLE_CHECK_INTERVAL_MS 50      // how often we check logic
#define HIGH_CONFIDENCE_THRESHOLD 0.7f
#define MAX_MEASURE_ATTEMPTS 4     // number of retries per angle
#define MEASURE_TIMEOUT_MS   100   // timeout per attempt
#define MAX_OBJECT_DISTANCE_CM 40.0f   // reject false close echoes
#define MIN_EDGE_CONSEC        2       // require 2 consecutive hits

#define SAFE_RESUME_DISTANCE_CM 35.0f      // Path must be clear beyond this distance to resume
#define PATH_RECHECK_INTERVAL_MS 2000      // Check if path is clear every 2 seconds while stopped

// Servo configuration
#define SERVO_PIN 15
#define SERVO_CENTER_ANGLE 90.0f
#define SERVO_SETTLE_MS 200


// Encoder and wheel parameters
#define ENCODER_TICKS_PER_REV 20
#define WHEEL_DIAMETER_CM 6.5f

#define TELEMETRY_INTERVAL_MS 500
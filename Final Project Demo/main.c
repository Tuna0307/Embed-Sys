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
#include "../shared/barcode_decoder.h"

// ==================== Configuration ====================
// WiFi and MQTT credentials are in shared/mqtt_telemetry.h

// Forward declare callbacks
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

// Hardware pins
#define LEFT_IR_PIN 26       // GP26 (ADC0) - Analog for PID line following
#define LEFT_IR_DO_PIN 27    // GP27 (GPIO) - Digital output from left sensor
#define RIGHT_IR_PIN 28      // GP28 (ADC2) - Analog (unused for now)
#define RIGHT_IR_DO_PIN 7    // GP7 (GPIO) - Digital output for barcode edge detection

// Line following parameters
#define BASE_SPEED 28
#define TURN_REDUCTION 20
#define LINE_KP 0.80f
#define LINE_KI 0.0f
#define LINE_KD 0.40f

// State machine
typedef enum {
    STATE_FOLLOW_LINE,
    STATE_BARCODE_PROCESSING,
    STATE_STOPPED
} robot_state_t;

static bool mqtt_enabled = false;
static robot_state_t current_state = STATE_FOLLOW_LINE;
static uint32_t last_telemetry_time = 0;

// PID state
static float line_error_sum = 0.0f;
static float line_last_error = 0.0f;

// Helper to determine turn direction
const char* get_turn_direction(char c) {
    // Right: A, C, E, G, I, K, M, O, Q, S, U, W, Y
    const char* right_chars = "ACEGIKMOQSUWY";
    // Left: B, D, F, H, J, L, N, P, R, T, V, X, Z
    const char* left_chars = "BDFHJLNPRTVXZ";

    if (strchr(right_chars, c)) return "RIGHT";
    if (strchr(left_chars, c)) return "LEFT";
    return "UNKNOWN";
}

// Execute turn based on direction
void execute_turn(const char* direction) {


    if (strcmp(direction, "RIGHT") == 0) {
        // Turn right: slow down right wheel, speed up left wheel
        motor_control(LEFT_MOTOR, DIR_FORWARD, 60);
        motor_control(RIGHT_MOTOR, DIR_FORWARD, 10);
        sleep_ms(800);  // Adjust timing as needed for 90-degree turn
    }
    else if (strcmp(direction, "LEFT") == 0) {
        // Turn left: slow down left wheel, speed up right wheel
        motor_control(LEFT_MOTOR, DIR_FORWARD, 10);
        motor_control(RIGHT_MOTOR, DIR_FORWARD, 60);
        sleep_ms(800);  // Adjust timing as needed for 90-degree turn
    }

    // Stop motors after turn
    motor_stop_all();
    sleep_ms(200);  // Brief pause before resuming
}

void follow_line() {
    // Single-sensor line following using LEFT sensor only (GP26/27)
    float error = ir_get_error_single();

    // PID calculation
    line_error_sum += error;
    line_error_sum = fmaxf(-10.0f, fminf(10.0f, line_error_sum));  // Anti-windup

    float derivative = error - line_last_error;
    line_last_error = error;

    float correction = (LINE_KP * error) + (LINE_KI * line_error_sum) + (LINE_KD * derivative);
    correction = fmaxf(-1.0f, fminf(1.0f, correction));  // Clamp to [-1, 1]

    // Calculate motor speeds (Demo 2 logic)
    int left_speed = BASE_SPEED - (int)(correction * TURN_REDUCTION);
    int right_speed = BASE_SPEED + (int)(correction * TURN_REDUCTION);
    
    // Ensure speeds are within valid range
    left_speed = fmaxf(0, fminf(100, left_speed));
    right_speed = fmaxf(0, fminf(100, right_speed));
    
    motor_control(LEFT_MOTOR, DIR_FORWARD, left_speed);
    motor_control(RIGHT_MOTOR, DIR_FORWARD, right_speed);
}

int main() {
    stdio_init_all();
    sleep_ms(2000);
    
    printf("Final Project Demo - v4 (Aggressive + Debug)\n");
    printf("Please rebuild and flash this version.\n");
    
    mqtt_enabled = mqtt_init();
    
    motor_setup();
    ir_setup(); // Sets up ADC and GPIO for IR sensors
    
    // Initialize barcode on RIGHT_IR_DO_PIN (GP7)
    barcode_decoder_init(RIGHT_IR_DO_PIN);
    
    // Register unified callback
    gpio_set_irq_enabled_with_callback(5, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &unified_gpio_callback);
    gpio_set_irq_enabled(17, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    gpio_set_irq_enabled(RIGHT_IR_DO_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    
    printf("Starting...\n");
    
    barcode_decoder_start_capture();
    
    while (true) {
        // Telemetry
        if (time_us_32() - last_telemetry_time > 500000) {
            if (mqtt_enabled) mqtt_loop();
            last_telemetry_time = time_us_32();
        }
        
        if (current_state == STATE_FOLLOW_LINE) {
            follow_line();
            
            // Check for barcode completion
            if (barcode_decoder_is_complete()) {
                motor_stop_all();
                current_state = STATE_BARCODE_PROCESSING;
            }
        }
        else if (current_state == STATE_BARCODE_PROCESSING) {
            if (barcode_decoder_process()) {
                const char* result = barcode_decoder_get_result();
                char c = result[0];
                const char* direction = get_turn_direction(c);

                printf("Barcode Detected: %s -> Turn %s\n", result, direction);

                if (mqtt_enabled) {
                    char msg[64];
                    snprintf(msg, sizeof(msg), "Barcode: %c, Action: Turn %s", c, direction);
                    mqtt_publish_custom("robot/barcode", msg);
                }

                // Execute the turn
                execute_turn(direction);
            } else {
                // Only print failure if we actually saw a significant number of edges
                // This filters out random noise (1-2 edges) from cluttering the log
                if (barcode_decoder_get_edge_count() > 10) {
                    printf("Barcode decode failed (Edges: %d)\n", barcode_decoder_get_edge_count());
                }
            }

            // Resume line following
            barcode_decoder_start_capture(); // Restart capture for next barcode
            current_state = STATE_FOLLOW_LINE;
        }
        
        sleep_ms(1);
    }
    return 0;
}

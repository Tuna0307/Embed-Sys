#include "ir_sensor_module.h"
#include <math.h>
#include <stdio.h>
#include "hardware/gpio.h"
#include "hardware/adc.h"

#define LEFT_ANALOG_PIN  26
#define RIGHT_ANALOG_PIN 28

// --- IMPORTANT: THRESHOLD VALUE ---
// The ADC value that distinguishes black from white.
// Tuned to 600 to match demo2_line_barcode usage and on-track calibration.
// Adjust with ir_read_and_print() if your surface/lighting changes.
#define LINE_THRESHOLD 600
// Hysteresis band around threshold to prevent rapid toggling
#define LINE_HYST 80

static bool last_left_black_state = false;
static bool last_right_black_state = false;

void ir_setup() {
    adc_init();
    adc_gpio_init(LEFT_ANALOG_PIN);
    adc_gpio_init(RIGHT_ANALOG_PIN);
}

void ir_read_and_print() {
    adc_select_input(0); // ADC0 is GP26 (Left)
    uint16_t left_analog = adc_read();

    adc_select_input(2); // ADC2 is GP28 (Right)
    uint16_t right_analog = adc_read();

    printf("IR SENSORS | LEFT ANALOG: %5u | RIGHT ANALOG: %5u\n", left_analog, right_analog);
}

uint16_t ir_read_left() {
    adc_select_input(0); // ADC0 is GP26 (Left)
    return adc_read();
}

uint16_t ir_read_right() {
    adc_select_input(2); // ADC2 is GP28 (Right)
    return adc_read();
}

float ir_get_error() {
    uint16_t left_val = ir_read_left();
    uint16_t right_val = ir_read_right();

    bool left_on_black = (left_val > LINE_THRESHOLD);
    bool right_on_black = (right_val > LINE_THRESHOLD);

    // Calculate error: -1.0 (need to turn left) to +1.0 (need to turn right)
    if (left_on_black && !right_on_black) {
        return 1.0f;  // Left sensor on black = robot too far left, turn RIGHT
    } else if (!left_on_black && right_on_black) {
        return -1.0f;  // Right sensor on black = robot too far right, turn LEFT
    } else {
        return 0.0f;  // Both on same surface (centered or lost)
    }
}

float ir_get_error_single() {
    // Single-sensor error calculation for edge tracking (LEFT sensor only)
    // Robot should ride along the LEFT EDGE of the black line
    // Positive error = sensor on white (too far from line) → turn LEFT (toward line)
    // Negative error = sensor on black (too far onto line) → turn RIGHT (away from line)

    uint16_t left_val = ir_read_left();

    // Calculate normalized error from -1.0 to +1.0
    // When on white (low value): POSITIVE error (turn LEFT toward line)
    // When on black (high value): NEGATIVE error (turn RIGHT away from line)
    // Note: Sign is inverted compared to raw sensor reading!
    float error = ((float)LINE_THRESHOLD - (float)left_val) / (float)LINE_THRESHOLD;

    // Clamp to [-1.0, +1.0] range
    if (error > 1.0f) error = 1.0f;
    if (error < -1.0f) error = -1.0f;

    return error;
}

bool ir_left_on_black() {
    return ir_read_left() > LINE_THRESHOLD;
}

bool ir_right_on_black() {
    return ir_read_right() > LINE_THRESHOLD;
}

uint16_t ir_get_threshold() { return LINE_THRESHOLD; }

bool ir_left_on_black_hysteresis() {
    uint16_t v = ir_read_left();
    uint16_t on_th = (LINE_THRESHOLD + LINE_HYST);
    uint16_t off_th = (LINE_THRESHOLD - LINE_HYST);
    if (last_left_black_state) {
        last_left_black_state = (v > off_th);
    } else {
        last_left_black_state = (v > on_th);
    }
    return last_left_black_state;
}

bool ir_right_on_black_hysteresis() {
    uint16_t v = ir_read_right();
    uint16_t on_th = (LINE_THRESHOLD + LINE_HYST);
    uint16_t off_th = (LINE_THRESHOLD - LINE_HYST);
    if (last_right_black_state) {
        last_right_black_state = (v > off_th);
    } else {
        last_right_black_state = (v > on_th);
    }
    return last_right_black_state;
}

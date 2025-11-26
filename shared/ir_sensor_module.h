#ifndef IR_SENSOR_MODULE_H
#define IR_SENSOR_MODULE_H

#include "pico/stdlib.h"

void ir_setup();

// This function is for debugging to find your threshold
void ir_read_and_print();

// Read individual IR sensors (returns ADC value 0-4095)
uint16_t ir_read_left();
uint16_t ir_read_right();

// NEW FUNCTION: Calculates the line position error for the PID controller (2-sensor).
float ir_get_error();

// Single-sensor error calculation for edge tracking (LEFT sensor only)
// Returns -1.0 to +1.0 based on analog reading relative to threshold
float ir_get_error_single();

// Helpers: evaluate black/white using centralized threshold
bool ir_left_on_black();
bool ir_right_on_black();

// Accessor for current threshold (for diagnostics/tuning UI)
uint16_t ir_get_threshold();

// Hysteresis-based detection (reduces chatter); maintains internal state
bool ir_left_on_black_hysteresis();
bool ir_right_on_black_hysteresis();

#endif

#ifndef ULTRASONIC_MODULE_H
#define ULTRASONIC_MODULE_H

#define ULTRASONIC_MIN_CM 11
#define ULTRASONIC_MAX_CM 250
#define ULTRASONIC_TIMEOUT_CM ((uint32_t)-1)

#include "pico/stdlib.h"

// Basic setup and low-level functions
void ultrasonic_setup(uint trig_pin, uint echo_pin);
void ultrasonic_start(void);
bool ultrasonic_is_busy(void);
bool ultrasonic_read_nonblocking(uint32_t *distance_cm);

// Blocking legacy function
uint32_t ultrasonic_get_distance_cm(void);

// New high-level management functions
void ultrasonic_set_trigger_interval(uint32_t interval_ms);
bool ultrasonic_should_trigger(void);
bool ultrasonic_start_reading(void);
bool ultrasonic_check_reading(uint32_t *distance);
uint32_t ultrasonic_get_last_valid_distance(void);
bool ultrasonic_is_reading_valid(uint32_t distance);

#endif
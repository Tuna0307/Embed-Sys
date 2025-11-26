#ifndef ULTRASONIC_MODULE2_H
#define ULTRASONIC_MODULE2_H

#include "pico/stdlib.h"

#define ULTRASONIC_MIN_CM 11  // minimum reliable distance in cm

// Opaque-ish instance type so multiple sensors can be used concurrently.
typedef struct {
	uint trig_pin;
	uint echo_pin;
	// internal state (users should treat these as opaque)
	volatile int _state;
	absolute_time_t _rise_time;
	absolute_time_t _start_time;
	absolute_time_t _stage_deadline;
} ultrasonic_t;

// Initialize an instance (configures GPIOs)
void ultrasonic_init(ultrasonic_t *dev, uint trig_pin, uint echo_pin);

// Blocking single-shot (legacy)
uint32_t ultrasonic_get_distance_cm_blocking(ultrasonic_t *dev);

// Non-blocking API for periodic use in control loops
void ultrasonic_start(ultrasonic_t *dev);                // trigger a new measurement if idle
bool ultrasonic_is_busy(ultrasonic_t *dev);              // true if a measurement is in progress
// returns true when measurement finished; sets distance ((uint32_t)-1) on timeout
bool ultrasonic_read_nonblocking(ultrasonic_t *dev, uint32_t *distance_cm);

// Compatibility wrappers for older code (optional)
static inline void ultrasonic_setup(uint trig_pin, uint echo_pin) {
	// helper that uses a temporary static instance if user called the old API
	static ultrasonic_t _singleton;
	ultrasonic_init(&_singleton, trig_pin, echo_pin);
}

static inline uint32_t ultrasonic_get_distance_cm() {
	static ultrasonic_t _singleton;
	return ultrasonic_get_distance_cm_blocking(&_singleton);
}

#endif // ULTRASONIC_MODULE2_H

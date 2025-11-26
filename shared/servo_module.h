#ifndef SERVO_MODULE_H
#define SERVO_MODULE_H

#include "pico/stdlib.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Initializes the servo PWM on the given GPIO pin and positions it at 90°.
// The servo expects a 50Hz signal with 500-2500µs pulse range.
void servo_init(uint pin);

// Moves the servo to the requested angle (degrees). The angle is clamped to
// the configured range (typically 0°-180°).
void servo_set_angle(float angle_deg);

// Returns the last commanded angle.
float servo_get_angle(void);

// Enable or disable the PWM output to the servo.
void servo_set_enabled(bool enabled);

#ifdef __cplusplus
}
#endif

#endif

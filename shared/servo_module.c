#include "servo_module.h"
#include "hardware/pwm.h"
#include <stdbool.h>

#define SERVO_MIN_ANGLE 0.0f
#define SERVO_MAX_ANGLE 180.0f
#define SERVO_MIN_PULSE_US 500.0f
#define SERVO_MAX_PULSE_US 2500.0f
#define SERVO_DEFAULT_ANGLE 90.0f

static uint servo_gpio = 0;
static uint servo_slice = 0;
static uint servo_channel = 0;
static bool servo_initialized = false;
static float current_angle = SERVO_DEFAULT_ANGLE;

void servo_init(uint pin) {
    servo_gpio = pin;
    current_angle = SERVO_DEFAULT_ANGLE;

    gpio_set_function(servo_gpio, GPIO_FUNC_PWM);
    servo_slice = pwm_gpio_to_slice_num(servo_gpio);
    servo_channel = pwm_gpio_to_channel(servo_gpio);

    pwm_config config = pwm_get_default_config();
    // 125MHz / 125 = 1MHz -> 1 tick = 1µs
    pwm_config_set_clkdiv(&config, 125.0f);
    pwm_config_set_wrap(&config, 20000); // 20ms period (50Hz)
    pwm_init(servo_slice, &config, true);

    servo_initialized = true;
    servo_set_angle(SERVO_DEFAULT_ANGLE);
}

static inline float clampf(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

void servo_set_angle(float angle_deg) {
    if (!servo_initialized) {
        return; // Not initialized
    }

    current_angle = clampf(angle_deg, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);

    float span = SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US;
    float pulse = SERVO_MIN_PULSE_US + (current_angle / (SERVO_MAX_ANGLE - SERVO_MIN_ANGLE)) * span;
    pwm_set_chan_level(servo_slice, servo_channel, (uint16_t)pulse);
}

float servo_get_angle(void) {
    return current_angle;
}

void servo_set_enabled(bool enabled) {
    if (!servo_initialized) return;
    pwm_set_enabled(servo_slice, enabled);
}

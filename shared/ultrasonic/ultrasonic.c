#include "ultrasonic.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"

// internal states for per-device state machine
typedef enum { US_IDLE = 0, US_WAIT_RISE, US_WAIT_FALL } us_state_t;

static inline void _trigger_pins(uint trig_pin) {
    gpio_put(trig_pin, 1);
    sleep_us(10);
    gpio_put(trig_pin, 0);
}

void ultrasonic_init(ultrasonic_t *dev, uint trig_pin, uint echo_pin) {
    dev->trig_pin = trig_pin;
    dev->echo_pin = echo_pin;
    dev->_state = US_IDLE;

    gpio_init(dev->trig_pin);
    gpio_set_dir(dev->trig_pin, GPIO_OUT);
    gpio_put(dev->trig_pin, 0);

    gpio_init(dev->echo_pin);
    gpio_set_dir(dev->echo_pin, GPIO_IN);
}

uint32_t ultrasonic_get_distance_cm_blocking(ultrasonic_t *dev) {
    _trigger_pins(dev->trig_pin);
    uint64_t width = 0;

    uint32_t timeout = 26100; // Max range timeout (~4.5 m)
    while (gpio_get(dev->echo_pin) == 0) {
        tight_loop_contents();
        if (--timeout == 0)
            return (uint32_t)-1;  // Timeout waiting for echo start
    }

    absolute_time_t start = get_absolute_time();
    while (gpio_get(dev->echo_pin) == 1) {
        width++;
        sleep_us(1);
        if (width > 26100)
            return (uint32_t)-1;  // Timeout waiting for echo end
    }
    absolute_time_t end = get_absolute_time();

    // Distance calculation: sound travels at ~343 m/s at 20°C
    // Round-trip time in microseconds / 58.8 = distance in cm
    // (More accurate than /58, which can cause ~1.4% error)
    uint32_t distance = (uint32_t)(absolute_time_diff_us(start, end) / 57.7f);
    if (distance < ULTRASONIC_MIN_CM) distance = ULTRASONIC_MIN_CM;
    return distance;
}

void ultrasonic_start(ultrasonic_t *dev) {
    if (dev->_state != US_IDLE) return;
    _trigger_pins(dev->trig_pin);
    dev->_state = US_WAIT_RISE;
    dev->_start_time = get_absolute_time();
    dev->_stage_deadline = delayed_by_us(dev->_start_time, 3000);
}

bool ultrasonic_is_busy(ultrasonic_t *dev) {
    return dev->_state != US_IDLE;
}

bool ultrasonic_read_nonblocking(ultrasonic_t *dev, uint32_t *distance_cm) {
    if (distance_cm) *distance_cm = 0;
    if (dev->_state == US_IDLE) return false;

    absolute_time_t now = get_absolute_time();
    switch (dev->_state) {
        case US_WAIT_RISE:
            if (absolute_time_diff_us(now, dev->_stage_deadline) <= 0) {
                dev->_state = US_IDLE;
                if (distance_cm) *distance_cm = (uint32_t)-1;
                return true;
            }
            if (gpio_get(dev->echo_pin)) {
                dev->_rise_time = now;
                dev->_stage_deadline = delayed_by_us(now, 30000);
                dev->_state = US_WAIT_FALL;
            }
            return false;

        case US_WAIT_FALL:
            if (absolute_time_diff_us(now, dev->_stage_deadline) <= 0) {
                dev->_state = US_IDLE;
                if (distance_cm) *distance_cm = (uint32_t)-1;
                return true;
            }
            if (!gpio_get(dev->echo_pin)) {
                uint32_t dur_us = (uint32_t)absolute_time_diff_us(dev->_rise_time, now);
                // Distance calculation: sound travels at ~343 m/s at 20°C
                // Round-trip time in microseconds / 58.8 = distance in cm
                // (More accurate than /58, which can cause ~1.4% error)
                uint32_t dist = (uint32_t)(dur_us / 57.7f);
                if (dist < ULTRASONIC_MIN_CM) dist = ULTRASONIC_MIN_CM;
                dev->_state = US_IDLE;
                if (distance_cm) *distance_cm = dist;
                return true;
            }
            return false;

        default:
            dev->_state = US_IDLE;
            return true;
    }
}



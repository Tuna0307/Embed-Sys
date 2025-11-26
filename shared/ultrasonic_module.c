#include "ultrasonic_module.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"

static uint TRIG_PIN;
static uint ECHO_PIN;

// Non-blocking state machine
typedef enum {
    US_IDLE = 0,
    US_WAIT_RISE,
    US_WAIT_FALL
} us_state_t;

static volatile us_state_t us_state = US_IDLE;
static absolute_time_t us_rise_time;
static absolute_time_t us_start_time;
static absolute_time_t us_stage_deadline;

void ultrasonic_setup(uint trig_pin, uint echo_pin) {
    TRIG_PIN = trig_pin;
    ECHO_PIN = echo_pin;
    gpio_init(TRIG_PIN);
    gpio_set_dir(TRIG_PIN, GPIO_OUT);
    gpio_init(ECHO_PIN);
    gpio_set_dir(ECHO_PIN, GPIO_IN);
}

void ultrasonic_trigger() {
    gpio_put(TRIG_PIN, 1);
    sleep_us(10);
    gpio_put(TRIG_PIN, 0);
}

uint32_t ultrasonic_get_distance_cm() {
    ultrasonic_trigger();
    uint64_t width = 0;

    uint32_t timeout = 26100; // Max range timeout
    while (gpio_get(ECHO_PIN) == 0) {
        tight_loop_contents();
        timeout--;
        if (timeout == 0) return 0;
    }

    absolute_time_t start = get_absolute_time();
    while (gpio_get(ECHO_PIN) == 1) {
        width++;
        sleep_us(1);
        if (width > 26100) return 0;
    }
    absolute_time_t end = get_absolute_time();

    return (uint32_t)absolute_time_diff_us(start, end) / 58;
}

// ==================== Non-blocking API ====================
void ultrasonic_start() {
    if (us_state != US_IDLE) return;
    ultrasonic_trigger();
    us_state = US_WAIT_RISE;
    us_start_time = get_absolute_time();
    // rise should occur quickly; set short deadline (3 ms)
    us_stage_deadline = delayed_by_us(us_start_time, 3000);
}

bool ultrasonic_is_busy() {
    return us_state != US_IDLE;
}

bool ultrasonic_read_nonblocking(uint32_t *distance_cm) {
    if (distance_cm) *distance_cm = 0;

    if (us_state == US_IDLE) return false;

    absolute_time_t now = get_absolute_time();

    switch (us_state) {
        case US_WAIT_RISE:
            if (absolute_time_diff_us(now, us_stage_deadline) <= 0) {
                // timeout waiting for rise
                us_state = US_IDLE;
                if (distance_cm) *distance_cm = 0;
                return true;
            }
            if (gpio_get(ECHO_PIN)) {
                us_rise_time = now;
                // wait up to 30 ms for fall
                us_stage_deadline = delayed_by_us(now, 30000);
                us_state = US_WAIT_FALL;
            }
            return false;
        case US_WAIT_FALL:
            if (absolute_time_diff_us(now, us_stage_deadline) <= 0) {
                // timeout waiting for fall
                us_state = US_IDLE;
                if (distance_cm) *distance_cm = 0;
                return true;
            }
            if (!gpio_get(ECHO_PIN)) {
                // pulse complete
                uint32_t dur_us = (uint32_t)absolute_time_diff_us(us_rise_time, now);
                us_state = US_IDLE;
                if (distance_cm) *distance_cm = dur_us / 58;
                return true;
            }
            return false;
        default:
            us_state = US_IDLE;
            return true;
    }
}
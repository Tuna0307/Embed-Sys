#include "motor_module.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include <stdio.h>

// Motor Pin Definitions based on wiring:
// Left Motor (controlled by LEFT_MOTOR constant)
#define M1A 10  // Positive Pin
#define M1B 11  // Negative Pin
// Right Motor (controlled by RIGHT_MOTOR constant)
#define M2A 9   // Negative Pin
#define M2B 8   // Positive Pin

// Encoder Pins
#define ENC_L 5   // Left encoder on GP5
#define ENC_R 17  // Right encoder on GP17

volatile int32_t left_encoder_count = 0;
volatile int32_t right_encoder_count = 0;

// Internal callback - called by unified handler in main
void encoder_callback_internal(uint gpio, uint32_t events) {
    // Count on both rising and falling edges for maximum sensitivity
    if (gpio == ENC_L) {
        left_encoder_count++;
    } else if (gpio == ENC_R) {
        right_encoder_count++;
    }
}

void motor_setup() {
    uint pins[] = {M1A, M1B, M2A, M2B};
    for (int i = 0; i < 4; i++) {
        gpio_set_function(pins[i], GPIO_FUNC_PWM);
        uint slice_num = pwm_gpio_to_slice_num(pins[i]);
        pwm_set_wrap(slice_num, 255);
    }
    gpio_init(ENC_L);
    gpio_set_dir(ENC_L, GPIO_IN);
    gpio_pull_up(ENC_L);  // Pull-up resistor

    gpio_init(ENC_R);
    gpio_set_dir(ENC_R, GPIO_IN);
    gpio_pull_up(ENC_R);  // Pull-up resistor

    // NOTE: Interrupts registered by unified handler in main() after all modules initialized
    printf("[Motor] Encoder pins configured: Left=GP%d, Right=GP%d\n", ENC_L, ENC_R);
}

// --- THIS IS THE FINAL, DEFINITIVE FUNCTION ---
void motor_control(uint motor, uint dir, uint8_t speed_percent) {
    uint8_t speed = (speed_percent > 100) ? 255 : (uint8_t)(speed_percent * 2.55);

    if (motor == LEFT_MOTOR) {
        // --- LOGIC FOR THE LEFT MOTOR ---
        uint slice_a = pwm_gpio_to_slice_num(M1A);
        uint chan_a = pwm_gpio_to_channel(M1A);
        uint slice_b = pwm_gpio_to_slice_num(M1B);
        uint chan_b = pwm_gpio_to_channel(M1B);

        // Corrected logic for motor direction
        if (dir == DIR_FORWARD) {
            pwm_set_chan_level(slice_a, chan_a, speed);
            pwm_set_chan_level(slice_b, chan_b, 0);
        } else { // DIR_BACKWARD
            pwm_set_chan_level(slice_a, chan_a, 0);
            pwm_set_chan_level(slice_b, chan_b, speed);
        }
        pwm_set_enabled(slice_a, true);
        pwm_set_enabled(slice_b, true);

    } else { // RIGHT_MOTOR
        // --- LOGIC FOR THE RIGHT MOTOR ---
        uint slice_a = pwm_gpio_to_slice_num(M2A);
        uint chan_a = pwm_gpio_to_channel(M2A);
        uint slice_b = pwm_gpio_to_slice_num(M2B);
        uint chan_b = pwm_gpio_to_channel(M2B);

        // Inverted logic: M2B is positive, M2A is negative
        if (dir == DIR_FORWARD) {
            pwm_set_chan_level(slice_a, chan_a, 0);
            pwm_set_chan_level(slice_b, chan_b, speed);
        } else { // DIR_BACKWARD
            pwm_set_chan_level(slice_a, chan_a, speed);
            pwm_set_chan_level(slice_b, chan_b, 0);
        }
        pwm_set_enabled(slice_a, true);
        pwm_set_enabled(slice_b, true);
    }
}
// --- END OF DEFINITIVE FUNCTION ---

void motor_stop_all() {
    motor_control(LEFT_MOTOR, DIR_FORWARD, 0);
    motor_control(RIGHT_MOTOR, DIR_FORWARD, 0);
}

int32_t motor_get_left_counts() { return left_encoder_count; }
int32_t motor_get_right_counts() { return right_encoder_count; }
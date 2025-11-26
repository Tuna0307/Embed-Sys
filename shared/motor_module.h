#ifndef MOTOR_MODULE_H
#define MOTOR_MODULE_H

#include "pico/stdlib.h"

#define DIR_FORWARD 1
#define DIR_BACKWARD 0
#define LEFT_MOTOR 0
#define RIGHT_MOTOR 1

void motor_setup();
void motor_control(uint motor, uint dir, uint8_t speed_percent);
void motor_stop_all();
int32_t motor_get_left_counts();
int32_t motor_get_right_counts();

#endif

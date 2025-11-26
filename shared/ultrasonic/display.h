#ifndef DISPLAY_H
#define DISPLAY_H

#include "ultrasonic/obstacle_detector.h"

void display_init(void);
void display_show_obstacle(const obstacle_status_t *status, float dist);

#endif // DISPLAY_H

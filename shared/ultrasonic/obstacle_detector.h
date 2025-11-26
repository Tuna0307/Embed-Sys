#ifndef OBSTACLE_DETECTOR_H
#define OBSTACLE_DETECTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"

// Copy of status structure used across modules
typedef struct {
    bool obstacle_detected;
    bool obstacle_too_close;
    float confidence;
    float estimated_width_cm;
    uint8_t trigger_reason;
} obstacle_status_t;

// Trigger reason codes
#define TRIGGER_SINGLE_READING       1
#define TRIGGER_CONSISTENT_READINGS  2
#define TRIGGER_SUDDEN_CHANGE        3
#define TRIGGER_TOO_CLOSE            4

typedef struct {
    float environment_baseline_cm;
    float detection_threshold_cm;
    float reverse_threshold_cm;
    float min_detection_distance;
    float max_detection_distance;
    float history[5];
    uint8_t history_index;
    float high_confidence_threshold;
    float low_confidence_threshold;
} obstacle_detector_t;

// Initialize detector with baseline and min/max thresholds
void detector_init(obstacle_detector_t *det);

// Evaluate a single distance reading and return status
obstacle_status_t detector_evaluate(obstacle_detector_t *det, float current_distance);

#endif // OBSTACLE_DETECTOR_H

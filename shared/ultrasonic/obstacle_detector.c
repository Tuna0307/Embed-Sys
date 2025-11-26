#include "obstacle_detector.h"
#include "./ultrasonic.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

// Configuration constants - easily tunable
#define AVOIDANCE_THRESHOLD_CM      20.0f  // Start avoiding at cm
#define REVERSE_THRESHOLD_CM        15.0f  // Prepare to reverse at cm
#define MAX_VALID_DISTANCE_CM       250.0f
#define BASELINE_UPDATE_MIN_CM      30.0f  // Only update baseline for distant readings
#define CONSISTENT_AVOIDANCE_COUNT  3      // Readings needed for consistent avoidance
#define CONSISTENT_REVERSE_COUNT    2      // Readings needed for consistent reverse
#define SUDDEN_DROP_RATIO           1.5f   // Ratio for sudden drop detection

// Width estimation constants
#define MIN_WIDTH_CM                5.0f
#define MAX_WIDTH_CM                15.0f
#define CLOSE_WIDTH_BASE_CM         8.0f
#define CLOSE_WIDTH_VARIATION_CM    4.0f
#define NORMAL_WIDTH_BASE_CM        5.0f
#define NORMAL_WIDTH_VARIATION_CM   10.0f

void detector_init(obstacle_detector_t *det) {
    det->environment_baseline_cm = 100.0f; // Reasonable default
    det->detection_threshold_cm = AVOIDANCE_THRESHOLD_CM;
    det->reverse_threshold_cm = REVERSE_THRESHOLD_CM;
    det->history_index = 0;
    memset(det->history, 0, sizeof(det->history));
    det->high_confidence_threshold = 0.7f;
    det->low_confidence_threshold = 0.3f;
}

static bool is_reading_valid(float distance) {
    if (distance == (float)(uint32_t)-1) return false;
    return (distance >= ULTRASONIC_MIN_CM && distance <= MAX_VALID_DISTANCE_CM);
}

static void update_environment_baseline(obstacle_detector_t *det, float current_distance) {
    // Only update baseline for distant readings to maintain consistent thresholds
    if (is_reading_valid(current_distance) && current_distance > BASELINE_UPDATE_MIN_CM) {
        det->environment_baseline_cm = det->environment_baseline_cm * 0.95f + current_distance * 0.05f;
    }
}

obstacle_status_t detector_evaluate(obstacle_detector_t *det, float current_distance) {
    obstacle_status_t status = {false, false, 0.0f, 0.0f, 0};

    if (current_distance == (float)(uint32_t)-1) {
        return status;
    }

    // Update history and baseline first
    det->history[det->history_index] = current_distance;
    det->history_index = (det->history_index + 1) % 5;
    update_environment_baseline(det, current_distance);

    // DEBUG: Print current reading and thresholds (disabled - too much output)
    // printf("[DETECTOR] Distance: %.1fcm, Avoid@%.1fcm, Reverse@%.1fcm\n",
    //        current_distance, det->detection_threshold_cm, det->reverse_threshold_cm);

    // CRITICAL FIX: Check reverse threshold FIRST with simple comparison
    if (current_distance < REVERSE_THRESHOLD_CM) {
        status.obstacle_detected = true;
        status.obstacle_too_close = true;
        status.confidence = 1.0f;
        status.trigger_reason = TRIGGER_TOO_CLOSE;
        status.estimated_width_cm = CLOSE_WIDTH_BASE_CM;
        // printf("[DEBUG] REVERSE TRIGGERED: %.1fcm < %.1fcm\n", current_distance, REVERSE_THRESHOLD_CM);
        return status;
    }

    // Check avoidance threshold
    if (current_distance < AVOIDANCE_THRESHOLD_CM) {
        status.obstacle_detected = true;
        status.trigger_reason = TRIGGER_SINGLE_READING;
        
        // SIMPLIFIED confidence calculation - no complex range math
        if (current_distance < REVERSE_THRESHOLD_CM * 1.5f) { // 16.5cm
            status.confidence = 0.9f; // High confidence when close to reverse threshold
        } else {
            // Linear confidence from 20cm down to 16.5cm
            float range = AVOIDANCE_THRESHOLD_CM - (REVERSE_THRESHOLD_CM * 1.5f);
            float position = current_distance - (REVERSE_THRESHOLD_CM * 1.5f);
            status.confidence = 0.3f + (0.6f * (position / range));
        }
        status.confidence = fmaxf(0.3f, fminf(1.0f, status.confidence));
        
        // printf("[DEBUG] AVOIDANCE TRIGGERED: %.1fcm < %.1fcm (conf: %.1f)\n", 
        //        current_distance, AVOIDANCE_THRESHOLD_CM, status.confidence);
    }

    // Enhanced consistency check with DIRECT threshold comparisons
    int avoidance_count = 0;
    int reverse_count = 0;
    for (int i = 0; i < 5; i++) {
        if (det->history[i] > 0) {
            if (det->history[i] < REVERSE_THRESHOLD_CM) {
                reverse_count++;
            } else if (det->history[i] < AVOIDANCE_THRESHOLD_CM) {
                avoidance_count++;
            }
        }
    }


    // printf("[DETECTOR] Consistency: %d reverse, %d avoidance readings\n", reverse_count, avoidance_count);
    
    // If multiple readings indicate reverse needed
    if (reverse_count >= CONSISTENT_REVERSE_COUNT) {
        status.obstacle_detected = true;
        status.obstacle_too_close = true;
        status.trigger_reason = TRIGGER_CONSISTENT_READINGS;
        status.confidence = fmaxf(status.confidence, 0.95f);
        // printf("[DEBUG] CONSISTENT REVERSE: %d readings < %.1fcm\n", reverse_count, REVERSE_THRESHOLD_CM);
    }
    // If multiple readings indicate avoidance needed
    else if (avoidance_count >= CONSISTENT_AVOIDANCE_COUNT && !status.obstacle_too_close) {
        status.obstacle_detected = true;
        status.trigger_reason = TRIGGER_CONSISTENT_READINGS;
        status.confidence = fmaxf(status.confidence, 0.8f);
        // printf("[DEBUG] CONSISTENT AVOIDANCE: %d readings < %.1fcm\n", avoidance_count, AVOIDANCE_THRESHOLD_CM);
    }

    // Estimate width based on confidence and distance
    if (status.obstacle_detected) {
        if (status.obstacle_too_close) {
            status.estimated_width_cm = CLOSE_WIDTH_BASE_CM;
        } else {
            status.estimated_width_cm = NORMAL_WIDTH_BASE_CM + (1.0f - status.confidence) * NORMAL_WIDTH_VARIATION_CM;
        }
        // Clamp width to reasonable bounds
        status.estimated_width_cm = fmaxf(MIN_WIDTH_CM, fminf(MAX_WIDTH_CM, status.estimated_width_cm));
    }

    return status;
}

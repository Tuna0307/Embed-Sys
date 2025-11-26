#include "pico/stdlib.h"
#include "hardware/adc.h"
#include <stdio.h>
#include <math.h>
#include "../shared/ultrasonic/ultrasonic.h"
#include "../shared/ultrasonic/obstacle_detector.h"
#include "../shared/ultrasonic/display.h"

// ==================== Configuration ====================
// Ultrasonic Sensor Configuration
#define ULTRASONIC_TRIGGER_PIN 1
#define ULTRASONIC_ECHO_PIN 0

#define ULTRASONIC_TRIGGER_INTERVAL_MS 200   // how often we trigger new pings
#define OBSTACLE_CHECK_INTERVAL_MS    50     // how often we check logic

#define HIGH_CONFIDENCE_THRESHOLD 0.7f

// Minimal globals: ultrasonic instance
static ultrasonic_t us_sensor;
// simple polling state (no sensor_manager)
static uint32_t last_trigger_ms = 0;
static bool us_measurement_pending = false;

// ==================== Main ====================
int main() {
    stdio_init_all();
    sleep_ms(2000);
    printf("\n=== ULTRASONIC NON-BLOCKING TEST ===\n");

    ultrasonic_init(&us_sensor, ULTRASONIC_TRIGGER_PIN, ULTRASONIC_ECHO_PIN);
    printf("[Init] ✓ Ultrasonic sensor initialized (min range: %d cm)\n", ULTRASONIC_MIN_CM);

    // Create detector and display
    obstacle_detector_t detector;
    detector_init(&detector);
    // display_init();

    // prime trigger timer to start immediately
    last_trigger_ms = to_ms_since_boot(get_absolute_time()) - ULTRASONIC_TRIGGER_INTERVAL_MS;

    // detector_init cleared history; no manual history initialization needed here

    while (true) {
        uint32_t now = to_ms_since_boot(get_absolute_time());

        // trigger new measurement if interval elapsed and no measurement pending
        if (!us_measurement_pending && (now - last_trigger_ms) >= ULTRASONIC_TRIGGER_INTERVAL_MS) {
            ultrasonic_start(&us_sensor);
            us_measurement_pending = true;
            last_trigger_ms = now;
        }

        // try to read measurement if pending
        if (us_measurement_pending) {
            uint32_t measured;
            if (ultrasonic_read_nonblocking(&us_sensor, &measured)) {
                us_measurement_pending = false;
                float distance_f = (float)measured;
                printf("[MAIN] Raw measurement: %ucm -> %.1fcm\n", measured, distance_f);
                obstacle_status_t status = detector_evaluate(&detector, distance_f);
                // display_show_obstacle(&status, distance_f);

                if (measured == (uint32_t)-1) {
                    printf("⏳ ACTION: No echo, possibly out of range\n");
                } else if (status.obstacle_detected) {
                    if (status.obstacle_too_close)
                        printf("🚨 ACTION: STOP / REVERSE IMMEDIATELY\n");
                    else if (status.confidence >= detector.high_confidence_threshold)
                        printf("⚠️  ACTION: START AVOIDANCE MANEUVER\n");
                    else
                        printf("🔍 ACTION: VERIFY OBSTACLE WITH SECOND SENSOR\n");
                } else {
                    printf("✅ ACTION: CONTINUE NORMAL OPERATION\n");
                }
            }
        }

        tight_loop_contents();
    }
}
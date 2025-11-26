#include "display.h"
#include <stdio.h>

void display_init(void) {
    // nothing needed for console
}

void display_show_obstacle(const obstacle_status_t *status, float dist) {
    printf("\n╔══════════════════════════════════════╗\n");
    printf("║     OBSTACLE DETECTION STATUS        ║\n");
    printf("╠═════════════════════════════════════╣\n");

    if (dist == (float)(uint32_t)-1)
        printf("║ Distance: Timeout / No Echo         ║\n");
    else
        printf("║ Distance: %6.1f cm                  ║\n", dist);

    printf("║ Detected: %-6s                    ║\n", status->obstacle_detected ? "YES" : "NO");
    printf("║ Too Close: %-5s                   ║\n", status->obstacle_too_close ? "YES" : "NO");
    printf("║ Confidence: %5.1f%%                ║\n", status->confidence * 100.0f);

    const char *reason = "NONE";
    switch (status->trigger_reason) {
        case TRIGGER_SINGLE_READING: reason = "SINGLE"; break;
        case TRIGGER_CONSISTENT_READINGS: reason = "CONSISTENT"; break;
        case TRIGGER_SUDDEN_CHANGE: reason = "SUDDEN_DROP"; break;
        case TRIGGER_TOO_CLOSE: reason = "TOO_CLOSE"; break;
    }
    printf("║ Trigger: %-12s             ║\n", reason);

    if (status->obstacle_detected)
        printf("║ Est. Width: %5.1f cm              ║\n", status->estimated_width_cm);

    const char *level = "LOW";
    if (status->confidence > 0.7f) level = "HIGH";
    else if (status->confidence > 0.3f) level = "MEDIUM";
    printf("║ Level: %-8s                    ║\n", level);
    printf("╚══════════════════════════════════════╝\n\n");
}

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "motor_module.h"
#include "ir_sensor_module.h"

// ===== LINE FOLLOWING CONFIGURATION =====
// Adjust these values for your track and sensor setup

// Speed settings (0-100%) - SMOOTH CURVE FOLLOWING
#define BASE_SPEED 25        // Normal forward speed (keep moderate for stability)
#define TURN_REDUCTION 15    // Aggressive turn for caster-wheel design (larger = sharper turn)

// IR Sensor threshold (adjust based on your sensors)
// Values ABOVE this threshold = BLACK (line detected)
// Values BELOW this threshold = WHITE (surface)
// Based on your readings: White ~100-300, Black ~1000-2600
#define LINE_THRESHOLD 600   // Midpoint between white and black values

// ===== MAIN PROGRAM =====

int main() {
    // Initialize USB serial for debugging
    stdio_init_all();
    sleep_ms(2000);  // Wait for USB connection
    
    printf("\n=== LINE FOLLOWING ROBOT ===\n");
    printf("Initializing...\n");
    
    // Setup modules
    motor_setup();
    ir_setup();
    
    printf("Robot ready! Starting line following...\n");
    printf("Press Ctrl+C to stop\n\n");
    
    // Main loop - simple line following
    while (true) {
        // Read IR sensors (ADC values)
        adc_select_input(0);  // Left sensor on GP26 (ADC0)
        uint16_t left_sensor = adc_read();
        
        adc_select_input(2);  // Right sensor on GP28 (ADC2)
        uint16_t right_sensor = adc_read();
        
        // Determine if each sensor sees black or white
        bool left_on_black = (left_sensor > LINE_THRESHOLD);
        bool right_on_black = (right_sensor > LINE_THRESHOLD);
        
        // Print sensor values for debugging (every 100ms)
        static uint32_t last_print = 0;
        if (time_us_32() - last_print > 100000) {
            printf("L:%u %s | R:%u %s\n", 
                   left_sensor, left_on_black ? "BLACK" : "WHITE",
                   right_sensor, right_on_black ? "BLACK" : "WHITE");
            last_print = time_us_32();
        }
        
        // ===== SMOOTH LINE FOLLOWING LOGIC =====
        // Goal: Keep both sensors on WHITE (centered between line edges)
        // When a sensor touches BLACK, steer AWAY from it back to center
        
        if (!left_on_black && !right_on_black) {
            // Both sensors on WHITE - robot is perfectly centered! ✓
            // Keep going straight at base speed
            motor_control(LEFT_MOTOR, DIR_FORWARD, BASE_SPEED);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, BASE_SPEED);
        }
        else if (left_on_black && !right_on_black) {
            // Left sensor touched BLACK - robot drifted too far LEFT
            // Correct by turning RIGHT (slow down left wheel, keep right normal)
            motor_control(LEFT_MOTOR, DIR_FORWARD, BASE_SPEED - TURN_REDUCTION);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, BASE_SPEED);
        }
        else if (!left_on_black && right_on_black) {
            // Right sensor touched BLACK - robot drifted too far RIGHT  
            // Correct by turning LEFT (keep left normal, slow down right wheel)
            motor_control(LEFT_MOTOR, DIR_FORWARD, BASE_SPEED);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, BASE_SPEED - TURN_REDUCTION);
        }
        else {
            // Both sensors on BLACK - robot is too far forward on the line
            // Slow down both wheels to regain control
            motor_control(LEFT_MOTOR, DIR_FORWARD, BASE_SPEED - 8);
            motor_control(RIGHT_MOTOR, DIR_FORWARD, BASE_SPEED - 8);
        }
        
        // NO DELAY - respond immediately to sensor changes!
        // sleep_ms(10);  // Removed for aggressive response
    }
    
    return 0;
}

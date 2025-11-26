#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "barcode_decoder.h"

int main() {
    // Initialize stdio for printf
    stdio_init_all();
    
    // Wait for USB serial connection (optional, for debugging)
    sleep_ms(2000);
    
    printf("\n=== Code 39 Barcode Decoder ===\n");
    printf("Place robot over barcode and press ENTER to start...\n");
    
    // Initialize barcode decoder
    barcode_decoder_init();
    printf("Decoder initialized on GP%d\n", BARCODE_IR_PIN);
    
    while (true) {
        // Wait for user input to start (optional)
        getchar();
        
        printf("\nStarting barcode capture...\n");
        
        // Start capturing
        barcode_decoder_start_capture();
        
        // Wait for barcode to complete (robot should be moving over barcode)
        while (!barcode_decoder_is_complete()) {
            sleep_ms(10);  // Small delay
            
            // Optional: Show edge count progress
            static uint32_t last_count = 0;
            uint32_t current_count = barcode_decoder_get_edge_count();
            if (current_count != last_count) {
                printf("Edges captured: %u\r", current_count);
                last_count = current_count;
            }
        }
        
        printf("\nCapture complete! Edges: %u\n", barcode_decoder_get_edge_count());
        
        // Process and decode
        printf("Processing barcode...\n");
        if (barcode_decoder_process()) {
            const char* result = barcode_decoder_get_result();
            printf("\n*** DECODED: [%s] ***\n\n", result);
            
            // Example: Take action based on decoded command
            if (strcmp(result, "LEFT") == 0) {
                printf("Command: Turn LEFT\n");
                // Call your motor control function here
                // motor_turn_left();
            } 
            else if (strcmp(result, "RIGHT") == 0) {
                printf("Command: Turn RIGHT\n");
                // motor_turn_right();
            }
            else if (strcmp(result, "STOP") == 0) {
                printf("Command: STOP\n");
                // motor_stop();
            }
            else if (strcmp(result, "UTURN") == 0) {
                printf("Command: U-TURN\n");
                // motor_uturn();
            }
            else {
                printf("Command: UNKNOWN - %s\n", result);
            }
        } else {
            printf("ERROR: Failed to decode barcode\n");
        }
        
        // Reset for next scan
        barcode_decoder_reset();
        printf("\nReady for next barcode. Press ENTER...\n");
    }
    
    return 0;
}
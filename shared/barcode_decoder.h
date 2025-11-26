#ifndef BARCODE_DECODER_H
#define BARCODE_DECODER_H

#include "pico/stdlib.h"
#include <stdbool.h>

// Configuration
#define MAX_EDGES 300              // Maximum edges to capture
#define MAX_ELEMENTS (MAX_EDGES-1) // Maximum bars/spaces
#define MAX_DECODED_LENGTH 20      // Maximum decoded characters

// Timing thresholds
#define MIN_PULSE_WIDTH_US 2000    // Ignore pulses shorter than 2ms (noise filter)
#define CAPTURE_TIMEOUT_US 2000000 // 2s timeout for capture completion
#define WIDE_NARROW_RATIO 2.0f     // Minimum ratio for wide vs narrow

// Public API
void barcode_decoder_init(uint gpio_pin);
void barcode_decoder_start_capture(void);
bool barcode_decoder_is_complete(void);
bool barcode_decoder_process(void);
const char* barcode_decoder_get_result(void);
void barcode_decoder_reset(void);
uint32_t barcode_decoder_get_edge_count(void);

// GPIO callback to be called from the unified handler
void barcode_gpio_callback_internal(uint gpio, uint32_t events);

// Debug functions
void barcode_decoder_print_raw_data(void);
void barcode_decoder_print_classification(void);

#endif // BARCODE_DECODER_H

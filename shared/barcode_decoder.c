#include "barcode_decoder.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "hardware/gpio.h"
#include "pico/time.h"

// Edge capture structure
typedef struct {
    uint32_t timestamp_us;
    bool is_rising;
} edge_t;

// Element (bar or space) structure
typedef struct {
    bool is_bar;
    uint32_t width_us;
    bool is_wide;
} element_t;

// Code 39 character encoding
typedef struct {
    char character;
    const char* pattern;  // 9 characters: 'n'=narrow, 'w'=wide
} code39_char_t;

// Code 39 lookup table
static const code39_char_t code39_table[] = {
    {'*', "nwnnwnwnn"}, // START/STOP
    {'0', "nnnwwnwnn"}, {'1', "wnnwnnnnw"}, {'2', "nnwwnnnnw"}, {'3', "wnwwnnnnn"},
    {'4', "nnnwwnnnw"}, {'5', "wnnwwnnnn"}, {'6', "nnwwwnnnn"}, {'7', "nnnwnnwnw"},
    {'8', "wnnwnnwnn"}, {'9', "nnwwnnwnn"},
    {'A', "wnnnnwnnw"}, {'B', "nnwnnwnnw"}, {'C', "wnwnnwnnn"}, {'D', "nnnnwwnnw"},
    {'E', "wnnnwwnnn"}, {'F', "nnwnwwnnn"}, {'G', "nnnnnwwnw"}, {'H', "wnnnnwwnn"},
    {'I', "nnwnnwwnn"}, {'J', "nnnnwwwnn"}, {'K', "wnnnnnnww"}, {'L', "nnwnnnnww"},
    {'M', "wnwnnnnwn"}, {'N', "nnnnwnnww"}, {'O', "wnnnwnnwn"}, {'P', "nnwnwnnwn"},
    {'Q', "nnnnnnwww"}, {'R', "wnnnnnwwn"}, {'S', "nnwnnnwwn"}, {'T', "nnnnwnwwn"},
    {'U', "wwnnnnnnw"}, {'V', "nwwnnnnnw"}, {'W', "wwwnnnnnn"}, {'X', "nwnnwnnnw"},
    {'Y', "wwnnwnnnn"}, {'Z', "nwwnwnnnn"}, {'-', "nwnnnnwnw"}, {'.', "wwnnnnwnn"},
    {' ', "nwwnnnwnn"}
};

#define CODE39_TABLE_SIZE (sizeof(code39_table) / sizeof(code39_char_t))

// State variables
static edge_t edges[MAX_EDGES];
static element_t elements[MAX_ELEMENTS];
static volatile uint32_t edge_count = 0;
static volatile uint32_t last_edge_time = 0;
static volatile bool capture_active = false;
static volatile bool capture_complete = false;
static char decoded_result[MAX_DECODED_LENGTH + 1];
static uint32_t element_count = 0;
static uint barcode_pin = 0;

// GPIO interrupt handler (exposed for unified callback)
void barcode_gpio_callback_internal(uint gpio, uint32_t events) {
    if (!capture_active) return;
    
    uint32_t now = time_us_32();
    
    // Debounce: Ignore edges that are too close to the last captured edge
    // Using 1000us (1ms) as the hardware debounce threshold to prevent buffer filling with noise
    if (edge_count > 0) {
        if ((now - edges[edge_count-1].timestamp_us) < 1000) {
            return;
        }
    }
    
    if (edge_count < MAX_EDGES) {
        edges[edge_count].timestamp_us = now;
        edges[edge_count].is_rising = (events & GPIO_IRQ_EDGE_RISE) != 0;
        edge_count++;
        last_edge_time = now;
    }
    
    if (edge_count >= MAX_EDGES) {
        capture_active = false;
        capture_complete = true;
    }
}

void barcode_decoder_init(uint gpio_pin) {
    barcode_pin = gpio_pin;
    gpio_init(barcode_pin);
    gpio_set_dir(barcode_pin, GPIO_IN);
    gpio_pull_up(barcode_pin);
    
    // Note: We do NOT register the callback here. 
    // The main application must register the unified callback and call barcode_gpio_callback_internal.
    
    barcode_decoder_reset();
}

void barcode_decoder_start_capture(void) {
    barcode_decoder_reset();
    capture_active = true;
    last_edge_time = time_us_32();
}

bool barcode_decoder_is_complete(void) {
    if (capture_complete) return true;
    
    // Check for timeout
    if (capture_active && edge_count > 0) {
        uint32_t now = time_us_32();
        if ((now - last_edge_time) > CAPTURE_TIMEOUT_US) {
            capture_active = false;
            capture_complete = true;
            // printf("\nTimeout - capture complete!\n"); // Commented out to reduce noise
        }
    }
    
    return capture_complete;
}

uint32_t barcode_decoder_get_edge_count(void) {
    return edge_count;
}

void barcode_decoder_reset(void) {
    edge_count = 0;
    element_count = 0;
    capture_active = false;
    capture_complete = false;
    memset(decoded_result, 0, sizeof(decoded_result));
}

// Convert edges to elements
static bool edges_to_elements(void) {
    if (edge_count < 2) return false;

    element_count = 0;
    bool current_is_bar = !edges[0].is_rising;

    printf("\n=== RAW WIDTHS ===\n");
    printf("Total edges captured: %u\n", edge_count);

    // Find first BAR (skip leading spaces)
    uint32_t start_edge = 0;
    if (!current_is_bar) {
        printf("Skipping leading SPACE, finding first BAR...\n");
        for (start_edge = 0; start_edge < edge_count - 1; start_edge++) {
            if (edges[start_edge].is_rising) {
                current_is_bar = true;
                printf("First BAR starts at edge %u\n", start_edge);
                break;
            }
        }
    }

    if (!current_is_bar) {
        printf("ERROR: No BAR found in captured data\n");
        return false;
    }

    // Convert edges to elements starting from first BAR
    for (uint32_t i = start_edge; i < edge_count - 1; i++) {
        uint32_t width = edges[i + 1].timestamp_us - edges[i].timestamp_us;

        if (width < MIN_PULSE_WIDTH_US) continue; // Filter noise only

        if (element_count < MAX_ELEMENTS) {
            elements[element_count].is_bar = current_is_bar;
            elements[element_count].width_us = width;
            printf("  Element %2u: %-5s %6u us\n",
                element_count,
                current_is_bar ? "BAR" : "SPACE",
                width);
            element_count++;
        }

        current_is_bar = !current_is_bar;
    }

    // Remove trailing space if exists
    if (element_count > 0 && !elements[element_count - 1].is_bar) {
        printf("Removing trailing SPACE at element %u\n", element_count - 1);
        element_count--;
    }

    printf("Total elements: %u (starting from first BAR)\n", element_count);
    printf("=================\n");

    return element_count > 0;
}

// Classify a 9-element block with adaptive thresholds
static void classify_9_element_block(uint32_t start_idx, bool is_first_block) {
    if (start_idx + 8 >= element_count) return;

    // printf("\n--- Classifying Block starting at Element %u ---\n", start_idx);

    // Collect bars and spaces separately (with their indices)
    typedef struct {
        uint32_t width;
        uint32_t idx;
    } width_info_t;

    width_info_t bars[5];  // Max 5 bars in 9 elements
    width_info_t spaces[5]; // Max 5 spaces in 9 elements
    uint32_t bar_count = 0;
    uint32_t space_count = 0;

    // First black bar handling: If searching for START asterisk and first element is a BAR
    // Auto-set it to NARROW and exclude from threshold calculation
    uint32_t start_offset = 0;
    if (is_first_block && elements[start_idx].is_bar) {
        // printf("  Element %2u: BAR    %6u us → NARROW (auto-set, first bar)\n",
        //     start_idx, elements[start_idx].width_us);
        elements[start_idx].is_wide = false;
        start_offset = 1; // Skip this element in threshold calculation
    }

    // Collect timings from the block (excluding first bar if auto-set)
    for (uint32_t i = start_offset; i < 9; i++) {
        uint32_t idx = start_idx + i;
        if (idx >= element_count) break;

        if (elements[idx].is_bar) {
            bars[bar_count].width = elements[idx].width_us;
            bars[bar_count].idx = idx;
            bar_count++;
        } else {
            spaces[space_count].width = elements[idx].width_us;
            spaces[space_count].idx = idx;
            space_count++;
        }
    }

    // printf("  Block contains: %u bars, %u spaces\n", bar_count, space_count);

    // Sort bars by width (descending)
    for (uint32_t i = 0; i < bar_count - 1; i++) {
        for (uint32_t j = i + 1; j < bar_count; j++) {
            if (bars[j].width > bars[i].width) {
                width_info_t temp = bars[i];
                bars[i] = bars[j];
                bars[j] = temp;
            }
        }
    }

    // Sort spaces by width (descending)
    for (uint32_t i = 0; i < space_count - 1; i++) {
        for (uint32_t j = i + 1; j < space_count; j++) {
            if (spaces[j].width > spaces[i].width) {
                width_info_t temp = spaces[i];
                spaces[i] = spaces[j];
                spaces[j] = temp;
            }
        }
    }

    // Mark 2 widest bars as WIDE, rest as NARROW
    for (uint32_t i = 0; i < bar_count; i++) {
        bool is_wide = (i < 2); // Top 2 are wide
        elements[bars[i].idx].is_wide = is_wide;
    }

    // Mark 1 widest space as WIDE, rest as NARROW
    for (uint32_t i = 0; i < space_count; i++) {
        bool is_wide = (i < 1); // Top 1 is wide
        elements[spaces[i].idx].is_wide = is_wide;
    }

    // Print classification results
    /*
    for (uint32_t i = 0; i < 9; i++) {
        uint32_t idx = start_idx + i;
        if (idx >= element_count) break;

        if (i == 0 && is_first_block && elements[idx].is_bar) {
            continue; // Already printed above (auto-set first bar)
        }

        printf("  Element %2u: %-5s %6u us → %s\n",
            idx,
            elements[idx].is_bar ? "BAR" : "SPACE",
            elements[idx].width_us,
            elements[idx].is_wide ? "WIDE" : "NARROW");
    }
    */
}

// Decode character at position
static char decode_character(uint32_t start_idx) {
    if (start_idx + 8 >= element_count) return '\0';
    
    char pattern[10];
    for (int i = 0; i < 9; i++) {
        pattern[i] = elements[start_idx + i].is_wide ? 'w' : 'n';
    }
    pattern[9] = '\0';
    
    // printf("  @ Element %u: Pattern %s → ", start_idx, pattern);
    
    for (uint32_t i = 0; i < CODE39_TABLE_SIZE; i++) {
        if (strcmp(pattern, code39_table[i].pattern) == 0) {
            // printf("'%c'\n", code39_table[i].character);
            return code39_table[i].character;
        }
    }
    
    // printf("'?'\n");
    return '?';
}

// Decode the barcode using adaptive shifting
static bool decode_barcode(void) {
    // printf("\n=== DECODING CODE 39 WITH ADAPTIVE SHIFTING ===\n");

    if (element_count < 9) {
        // printf("ERROR: Not enough elements (need at least 9)\n");
        return false;
    }

    // Try every position as a potential START
    // We need at least 9 (Start) + 1 (Gap) + 9 (Char) = 19 elements to decode a char
    for (uint32_t start_idx = 0; start_idx + 18 < element_count; start_idx++) {
        // 1. Check if this position starts with a BAR
        if (!elements[start_idx].is_bar) continue;

        // 2. Check if this block is a START asterisk
        // Enable auto-narrow for first bar if it's the very first element or we suspect it's start
        classify_9_element_block(start_idx, true);
        char ch = decode_character(start_idx);

        if (ch == '*') {
            // printf("\n*** Found potential START asterisk at element %u ***\n", start_idx);
            
            // 3. Try to decode character after this START
            // Window start: start_idx + 9 (Gap) + 1 (Next Bar)
            // But we use sliding window to handle gap variations
            int window_search_start = start_idx + 9;
            
            for (uint32_t window_offset = 0; window_offset <= 5; window_offset++) {
                int char_idx = window_search_start + window_offset;
                
                if (char_idx + 8 >= element_count) break;
                
                if (!elements[char_idx].is_bar) continue;
                
                classify_9_element_block(char_idx, false);
                char decoded_char = decode_character(char_idx);
                
                if (decoded_char != '?' && decoded_char != '*') {
                    // printf("  Successfully decoded: '%c'\n", decoded_char);
                    decoded_result[0] = decoded_char;
                    decoded_result[1] = '\0';
                    
                    // printf("\n=== DECODING SUCCESS (Single Letter Mode) ===\n");
                    // printf("Decoded character: '%c'\n", decoded_result[0]);
                    // printf("========================\n");
                    return true;
                }
            }
            // printf("  Could not decode valid character after this asterisk. Continuing search...\n");
        }
    }

    // printf("\nERROR: Could not find valid START+CHAR sequence\n");
    return false;
}

static void reverse_elements(void) {
    for (uint32_t i = 0; i < element_count / 2; i++) {
        element_t temp = elements[i];
        elements[i] = elements[element_count - 1 - i];
        elements[element_count - 1 - i] = temp;
    }
    // printf("\n--- Elements Reversed ---\n");
}

bool barcode_decoder_process(void) {
    // printf("\nStarting barcode processing...\n");

    if (!edges_to_elements()) return false;

    // Try forward decode
    if (decode_barcode()) {
        return true;
    }

    // Try reverse decode
    // printf("\nForward decode failed. Trying reverse scan...\n");
    reverse_elements();
    
    if (decode_barcode()) {
        // printf("Reverse scan successful!\n");
        return true;
    }

    return false;
}

const char* barcode_decoder_get_result(void) {
    return decoded_result;
}

void barcode_decoder_print_raw_data(void) {
    // Already printed in edges_to_elements
}

void barcode_decoder_print_classification(void) {
    // Already printed in classify_elements
}

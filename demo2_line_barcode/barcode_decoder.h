#ifndef BARCODE_DECODER_H
#define BARCODE_DECODER_H

#include "pico/stdlib.h"
#include <stdbool.h>

// Barcode commands
typedef enum {
    BARCODE_NONE = 0,
    BARCODE_LEFT,
    BARCODE_RIGHT,
    BARCODE_ERROR
} barcode_command_t;

// Barcode decoder state
typedef struct {
    bool is_scanning;
    bool barcode_detected;
    barcode_command_t last_command;
    char last_barcode[16];
    uint32_t detection_time;
} barcode_state_t;

/**
 * @brief Initialize barcode decoder with GPIO interrupts on BOTH sensors
 * @param left_ir_digital_pin GPIO pin for LEFT IR sensor DO (digital output)
 * @param right_ir_digital_pin GPIO pin for RIGHT IR sensor DO (digital output)
 * Note: Both sensors can detect barcodes - whichever sees it first wins!
 */
void barcode_init(uint8_t left_ir_digital_pin, uint8_t right_ir_digital_pin);

/**
 * @brief Update barcode scanner (call in main loop)
 * @return True if new barcode detected
 */
bool barcode_update();

/**
 * @brief Get last detected barcode command
 * @return Barcode command
 */
barcode_command_t barcode_get_command();

/**
 * @brief Get last barcode string
 * @return Pointer to barcode string
 */
const char* barcode_get_string();

/**
 * @brief Get command name as string
 * @param cmd Command enum
 * @return Command name
 */
const char* barcode_command_name(barcode_command_t cmd);

/**
 * @brief Reset barcode state (after processing)
 */
void barcode_reset();

/**
 * @brief Get current barcode state
 * @return Pointer to state struct
 */
barcode_state_t* barcode_get_state();

/**
 * @brief Enable barcode scanning (call when approaching junction)
 */
void barcode_enable();

/**
 * @brief Disable barcode scanning (call during normal line following)
 */
void barcode_disable();

#endif // BARCODE_DECODER_H

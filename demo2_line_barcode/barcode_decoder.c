#include "barcode_decoder.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include <stdio.h>
#include <string.h>

#define BARCODE_BUFFER_SIZE 64
#define MIN_EDGE_INTERVAL_US 150
#define MAX_EDGE_INTERVAL_US 20000
#define GAP_RESET_INTERVAL_US 40000
#define BARCODE_IDLE_TIMEOUT_US 100000
#define MIN_WIDE_RATIO 1.8f
#define MAX_WIDE_RATIO 4.5f
#define MIN_SPAN_FRACTION 0.25f

typedef struct {
    char character;
    const char* pattern;  // W = wide, N = narrow
} code39_char_t;

static const code39_char_t CODE39_TABLE[] = {
    {'*', "NWNNWNWNN"},  // Start/stop
    {'0', "NNNWWNWNN"},
    {'1', "WNNWNNNNW"},
    {'2', "NNWWNNNNW"},
    {'3', "WNWWNNNNN"},
    {'4', "NNNWWNNNW"},
    {'5', "WNNWWNNNN"},
    {'6', "NNWWWNNNN"},
    {'7', "NNNWNNWNW"},
    {'8', "WNNWNNWNN"},
    {'9', "NNWWNNWNN"},
    {'A', "WNNNNWNNW"},
    {'B', "NNWNNWNNW"},
    {'C', "WNWNNWNNN"},
    {'D', "NNNNWWNNW"},
    {'E', "WNNNWWNNN"},
    {'F', "NNWNWWNNN"},
    {'G', "NNNNNWWNW"},
    {'H', "WNNNNWWNN"},
    {'I', "NNWNNWWNN"},
    {'J', "NNNNWWWNN"},
    {'K', "WNNNNNNWW"},
    {'L', "NNWNNNNWW"},
    {'M', "WNWNNNNWN"},
    {'N', "NNNNWNNWW"},
    {'O', "WNNNWNNWN"},
    {'P', "NNWNWNNWN"},
    {'Q', "NNNNNNWWW"},
    {'R', "WNNNNNWWN"},
    {'S', "NNWNNNWWN"},
    {'T', "NNNNWNWWN"},
    {'U', "WWNNNNNNW"},
    {'V', "NWWNNNNNW"},
    {'W', "WWWNNNNNN"},
    {'X', "NWNNWNNNW"},
    {'Y', "WWNNWNNNN"},
    {'Z', "NWWNWNNNN"},
    {'-', "NWNNNNWNW"},
    {'.', "WWNNNNWNN"},
    {' ', "NWWNNNWNN"},  // Space character
    {'$', "NWNWNWNNN"},
    {'/', "NWNWNNNWN"},
    {'+', "NWNNNWNWN"},
    {'%', "NNNWNWNWN"},
};

#define CODE39_TABLE_SIZE (sizeof(CODE39_TABLE) / sizeof(code39_char_t))

static struct {
    uint8_t left_ir_pin;
    uint8_t right_ir_pin;
    barcode_state_t state;

    uint32_t timings[32];
    uint8_t timing_count;
    char decoded_chars[16];
    uint8_t char_count;

    uint8_t active_sensor;
    uint32_t last_activity_time;

    volatile uint32_t edge_durations[BARCODE_BUFFER_SIZE];
    volatile uint8_t edge_sensors[BARCODE_BUFFER_SIZE];
    volatile uint8_t edge_head;
    volatile uint8_t edge_tail;
    volatile bool edge_overflow;

    uint32_t last_edge_time_left;
    uint32_t last_edge_time_right;

    bool scanning_enabled;
    bool has_start_marker;
} barcode;

static inline uint8_t next_index(uint8_t index) {
    return (uint8_t)((index + 1) % BARCODE_BUFFER_SIZE);
}

static void queue_push(uint8_t sensor, uint32_t duration, bool is_gap) {
    uint8_t next = next_index(barcode.edge_head);
    if (next == barcode.edge_tail) {
        barcode.edge_tail = next_index(barcode.edge_tail);
        barcode.edge_overflow = true;
    }
    barcode.edge_sensors[barcode.edge_head] = is_gap ? 0 : sensor;
    barcode.edge_durations[barcode.edge_head] = is_gap ? 0 : duration;
    barcode.edge_head = next;
}

static bool queue_pop(uint32_t* duration, uint8_t* sensor, bool* is_gap) {
    uint32_t status = save_and_disable_interrupts();
    bool has_data = (barcode.edge_head != barcode.edge_tail);
    if (has_data) {
        uint32_t raw_duration = barcode.edge_durations[barcode.edge_tail];
        uint8_t raw_sensor = barcode.edge_sensors[barcode.edge_tail];
        barcode.edge_tail = next_index(barcode.edge_tail);
        *is_gap = (raw_duration == 0 || raw_sensor == 0);
        *duration = raw_duration;
        *sensor = raw_sensor;
    }
    restore_interrupts(status);
    return has_data;
}

static void queue_clear(void) {
    uint32_t status = save_and_disable_interrupts();
    barcode.edge_head = 0;
    barcode.edge_tail = 0;
    barcode.edge_overflow = false;
    restore_interrupts(status);
}

static void reset_sequence(void) {
    barcode.timing_count = 0;
    barcode.char_count = 0;
    barcode.active_sensor = 0;
    barcode.last_edge_time_left = 0;
    barcode.last_edge_time_right = 0;
    barcode.has_start_marker = false;
}

static char decode_timing_pattern(void) {
    if (barcode.timing_count < 9) {
        return '\0';
    }

    uint32_t min_val = barcode.timings[0];
    uint32_t max_val = barcode.timings[0];
    for (uint8_t i = 1; i < 9; i++) {
        if (barcode.timings[i] < min_val) {
            min_val = barcode.timings[i];
        }
        if (barcode.timings[i] > max_val) {
            max_val = barcode.timings[i];
        }
    }

    uint32_t span = max_val - min_val;
    if (span < (uint32_t)(min_val * MIN_SPAN_FRACTION)) {
        // Not enough separation between narrow and wide elements – treat as noise
        return '\0';
    }

    uint32_t threshold = min_val + (span / 2);
    char pattern[10];
    uint8_t wide_count = 0;
    uint32_t wide_sum = 0;
    uint32_t narrow_sum = 0;
    for (uint8_t i = 0; i < 9; i++) {
        bool is_wide = (barcode.timings[i] > threshold);
        pattern[i] = is_wide ? 'W' : 'N';
        if (is_wide) {
            wide_count++;
            wide_sum += barcode.timings[i];
        } else {
            narrow_sum += barcode.timings[i];
        }
    }
    pattern[9] = '\0';

    if (wide_count != 3 || wide_sum == 0 || narrow_sum == 0) {
        return '\0';
    }

    float avg_wide = (float)wide_sum / wide_count;
    float avg_narrow = (float)narrow_sum / (9 - wide_count);
    float ratio = avg_wide / avg_narrow;
    if (ratio < MIN_WIDE_RATIO || ratio > MAX_WIDE_RATIO) {
        return '\0';
    }

    char matched = '\0';
    for (uint8_t i = 0; i < CODE39_TABLE_SIZE; i++) {
        if (strcmp(pattern, CODE39_TABLE[i].pattern) == 0) {
            matched = CODE39_TABLE[i].character;
            break;
        }
    }

    const char* label = "UNKNOWN";
    char label_buf[12];
    if (matched != '\0') {
        switch (matched) {
            case '*':
                label = "START/STOP";
                break;
            case ' ':
                label = "SPACE";
                break;
            default:
                label_buf[0] = matched;
                label_buf[1] = '\0';
                label = label_buf;
                break;
        }
    }

    printf("[Barcode DEBUG] Pattern=%s -> %s (min=%lu, max=%lu, ratio=%.2f)\n",
           pattern,
           label,
           (unsigned long)min_val,
           (unsigned long)max_val,
           ratio);

    return matched;
}

static void handle_decoded_char(char decoded) {
    if (decoded == '\0') {
        return;
    }

    if (decoded == '*') {
        if (!barcode.has_start_marker) {
            // Start marker detected, prepare to capture data characters.
            barcode.has_start_marker = true;
            barcode.char_count = 0;
            barcode.decoded_chars[0] = '\0';
            return;
        }

        if (barcode.char_count == 0) {
            // Received stop marker immediately after start; treat as noise.
            barcode.has_start_marker = false;
            barcode.decoded_chars[0] = '\0';
            return;
        }

        barcode.decoded_chars[barcode.char_count] = '\0';

        // Map letters A-Z to LEFT or RIGHT based on position in alphabet
        // Move Right: A, C, E, G, I, K, M, O, Q, S, U, W, Y (odd positions: 1,3,5,7,9,11,13,15,17,19,21,23,25)
        // Move Left: B, D, F, H, J, L, N, P, R, T, V, X, Z (even positions: 2,4,6,8,10,12,14,16,18,20,22,24,26)
        if (strlen(barcode.decoded_chars) == 1) {
            char letter = barcode.decoded_chars[0];
            if (letter >= 'A' && letter <= 'Z') {
                // Check if letter is in the RIGHT group (odd positions)
                if (letter == 'A' || letter == 'C' || letter == 'E' || letter == 'G' ||
                    letter == 'I' || letter == 'K' || letter == 'M' || letter == 'O' ||
                    letter == 'Q' || letter == 'S' || letter == 'U' || letter == 'W' ||
                    letter == 'Y') {
                    barcode.state.last_command = BARCODE_RIGHT;
                }
                // Check if letter is in the LEFT group (even positions)
                else if (letter == 'B' || letter == 'D' || letter == 'F' || letter == 'H' ||
                         letter == 'J' || letter == 'L' || letter == 'N' || letter == 'P' ||
                         letter == 'R' || letter == 'T' || letter == 'V' || letter == 'X' ||
                         letter == 'Z') {
                    barcode.state.last_command = BARCODE_LEFT;
                } else {
                    barcode.state.last_command = BARCODE_ERROR;
                }
            } else {
                barcode.state.last_command = BARCODE_ERROR;
            }
        } else {
            barcode.state.last_command = BARCODE_ERROR;
        }

        strncpy(barcode.state.last_barcode, barcode.decoded_chars, sizeof(barcode.state.last_barcode) - 1);
        barcode.state.last_barcode[sizeof(barcode.state.last_barcode) - 1] = '\0';
        barcode.state.barcode_detected = true;
        barcode.state.detection_time = time_us_32();
        printf("[Barcode] Decoded '%s' -> %s\n", barcode.decoded_chars, barcode_command_name(barcode.state.last_command));

        barcode.char_count = 0;
        barcode.decoded_chars[0] = '\0';
        barcode.active_sensor = 0;
        barcode.has_start_marker = false;
        queue_clear();
        barcode.last_activity_time = 0;
        return;
    }

    if (!barcode.has_start_marker) {
        // Ignore stray characters until a start marker arrives.
        return;
    }

    if (barcode.char_count < (sizeof(barcode.decoded_chars) - 1)) {
        barcode.decoded_chars[barcode.char_count++] = decoded;
    }
}

// Internal callback - called by unified handler in main
void barcode_gpio_callback_internal(uint gpio, uint32_t events) {
    (void)events;

    uint32_t now = time_us_32();

    if (!barcode.scanning_enabled) {
        if (gpio == barcode.left_ir_pin) {
            barcode.last_edge_time_left = now;
        } else if (gpio == barcode.right_ir_pin) {
            barcode.last_edge_time_right = now;
        }
        return;
    }

    uint32_t* last_edge_time = (gpio == barcode.left_ir_pin)
                                   ? &barcode.last_edge_time_left
                                   : &barcode.last_edge_time_right;

    if (barcode.active_sensor == 0) {
        barcode.active_sensor = gpio;
    } else if (barcode.active_sensor != gpio) {
        // Ignore edges from the other sensor while decoding a sequence.
        *last_edge_time = now;
        return;
    }

    if (*last_edge_time != 0) {
        uint32_t interval = now - *last_edge_time;
        if (interval >= MIN_EDGE_INTERVAL_US && interval <= MAX_EDGE_INTERVAL_US) {
            queue_push(gpio, interval, false);
        } else if (interval > GAP_RESET_INTERVAL_US) {
            queue_push(0, 0, true);
        }
    }

    *last_edge_time = now;
    barcode.last_activity_time = now;
}

void barcode_init(uint8_t left_ir_digital_pin, uint8_t right_ir_digital_pin) {
    memset(&barcode, 0, sizeof(barcode));

    barcode.left_ir_pin = left_ir_digital_pin;
    barcode.right_ir_pin = right_ir_digital_pin;
    barcode.state.last_command = BARCODE_NONE;
    barcode.state.last_barcode[0] = '\0';

    gpio_init(left_ir_digital_pin);
    gpio_set_dir(left_ir_digital_pin, GPIO_IN);
    gpio_pull_up(left_ir_digital_pin);

    gpio_init(right_ir_digital_pin);
    gpio_set_dir(right_ir_digital_pin, GPIO_IN);
    gpio_pull_up(right_ir_digital_pin);

    queue_clear();
    reset_sequence();

    // NOTE: Interrupts registered by unified handler in main() after all modules initialized
    printf("[Barcode] Pins configured: GP%d (LEFT) and GP%d (RIGHT)\n",
           left_ir_digital_pin,
           right_ir_digital_pin);
}

bool barcode_update() {
    if (!barcode.scanning_enabled) {
        barcode.state.is_scanning = false;
        return false;
    }

    barcode.state.is_scanning = true;
    bool detected = false;

    if (barcode.edge_overflow) {
        printf("[Barcode WARN] Edge buffer overflow - consider reducing speed or increasing buffer size\n");
        barcode.edge_overflow = false;
    }

    uint32_t duration = 0;
    uint8_t sensor = 0;
    bool is_gap = false;

    while (queue_pop(&duration, &sensor, &is_gap)) {
        if (is_gap || sensor == 0) {
            reset_sequence();
            continue;
        }

        if (barcode.active_sensor == 0) {
            barcode.active_sensor = sensor;
        } else if (sensor != barcode.active_sensor) {
            barcode.active_sensor = sensor;
            barcode.timing_count = 0;
            barcode.char_count = 0;
        }

        if (barcode.timing_count < (sizeof(barcode.timings) / sizeof(barcode.timings[0]))) {
            barcode.timings[barcode.timing_count++] = duration;
        }

        if (barcode.timing_count >= 9) {
            char decoded = decode_timing_pattern();
            barcode.timing_count = 0;
            handle_decoded_char(decoded);
            detected |= barcode.state.barcode_detected;
        }
    }

    uint32_t now = time_us_32();
    if (barcode.last_activity_time != 0 && (now - barcode.last_activity_time) > BARCODE_IDLE_TIMEOUT_US) {
        reset_sequence();
        barcode.last_activity_time = 0;
    }

    return detected;
}

barcode_command_t barcode_get_command() {
    return barcode.state.last_command;
}

const char* barcode_get_string() {
    return barcode.state.last_barcode;
}

const char* barcode_command_name(barcode_command_t cmd) {
    switch (cmd) {
        case BARCODE_LEFT:
            return "LEFT";
        case BARCODE_RIGHT:
            return "RIGHT";
        case BARCODE_ERROR:
            return "ERROR";
        default:
            return "NONE";
    }
}

void barcode_reset() {
    barcode.state.barcode_detected = false;
    barcode.state.last_command = BARCODE_NONE;
    barcode.state.last_barcode[0] = '\0';
    queue_clear();
    reset_sequence();
}

barcode_state_t* barcode_get_state() {
    return &barcode.state;
}

void barcode_enable() {
    if (!barcode.scanning_enabled) {
        barcode.scanning_enabled = true;
        barcode.state.is_scanning = true;
        barcode.state.barcode_detected = false;
        queue_clear();
        reset_sequence();
        printf("[Barcode] Scanning ENABLED\n");
    }
}

void barcode_disable() {
    if (barcode.scanning_enabled) {
        barcode.scanning_enabled = false;
        barcode.state.is_scanning = false;
        queue_clear();
        reset_sequence();
        printf("[Barcode] Scanning DISABLED\n");
    }
}


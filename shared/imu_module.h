#ifndef IMU_MODULE_H
#define IMU_MODULE_H

#include "pico/stdlib.h"
#include <stdbool.h>

// Raw sensor data
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} imu_raw_data_t;

// Filtered/processed data
typedef struct {
    float accel_x_g;      // Acceleration in g
    float accel_y_g;
    float accel_z_g;
    float pitch;          // Pitch angle (degrees)
    float roll;           // Roll angle (degrees)
    float heading;        // Heading from magnetometer (degrees, 0-360)
    bool data_valid;
} imu_data_t;

// Initialize IMU (GY-511 with LSM303DLHC)
void imu_setup();

// Read raw accelerometer data
void imu_read_accel_raw(imu_raw_data_t *data);

// Read and process IMU data with filtering
void imu_read_filtered(imu_data_t *data);

// Calibrate IMU (call when robot is stationary and level)
void imu_calibrate();

// Get heading change since last call (for rotation tracking)
float imu_get_heading_change();

// Reset heading to zero
void imu_reset_heading();

float imu_get_yaw(void);

#endif

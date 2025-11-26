#include "imu_module.h"
#include "hardware/i2c.h"
#include <math.h>
#include <stdio.h>

// GY-511 (LSM303DLHC) Configuration
#define I2C_PORT i2c1
#define I2C_SDA_PIN 2
#define I2C_SCL_PIN 3

// Accelerometer address and registers
#define ACCEL_ADDR 0x19
#define CTRL_REG1_A 0x20
#define OUT_X_L_A 0x28

// Magnetometer address and registers  
#define MAG_ADDR 0x1E
#define CRA_REG_M 0x00
#define MR_REG_M 0x02
#define OUT_X_H_M 0x03

// Calibration offsets
static float accel_offset_x = 0.0f;
static float accel_offset_y = 0.0f;
static float accel_offset_z = 0.0f;

// Heading tracking
static float current_heading = 0.0f;
static float last_heading = 0.0f;

// Complementary filter alpha (0.0-1.0, higher = more weight to new data)
#define FILTER_ALPHA 0.2f

// Previous filtered values for complementary filter
static float filtered_accel_x = 0.0f;
static float filtered_accel_y = 0.0f;
static float filtered_accel_z = 0.0f;

void imu_setup() {
    // Initialize I2C
    i2c_init(I2C_PORT, 400 * 1000); // 400 kHz
    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_PIN);
    gpio_pull_up(I2C_SCL_PIN);
    
    sleep_ms(100); // Wait for sensors to power up

    // Configure accelerometer (50Hz, all axes enabled) with timeout
    uint8_t accel_config[] = {CTRL_REG1_A, 0x27};
    int accel_result = i2c_write_timeout_us(I2C_PORT, ACCEL_ADDR, accel_config, 2, false, 50000);

    // Configure magnetometer (15Hz output rate) with timeout
    uint8_t mag_config1[] = {CRA_REG_M, 0x10};
    int mag1_result = i2c_write_timeout_us(I2C_PORT, MAG_ADDR, mag_config1, 2, false, 50000);

    // Enable magnetometer continuous mode with timeout
    uint8_t mag_config2[] = {MR_REG_M, 0x00};
    int mag2_result = i2c_write_timeout_us(I2C_PORT, MAG_ADDR, mag_config2, 2, false, 50000);

    sleep_ms(100);

    if (accel_result == PICO_ERROR_GENERIC || mag1_result == PICO_ERROR_GENERIC || mag2_result == PICO_ERROR_GENERIC) {
        printf("⚠ IMU initialization failed (I2C timeout) - check wiring!\n");
    } else {
        printf("IMU initialized (GY-511 LSM303DLHC)\n");
    }
}

void imu_read_accel_raw(imu_raw_data_t *data) {
    uint8_t buffer[6];
    uint8_t start_reg = OUT_X_L_A | 0x80; // Auto-increment

    // Use timeout to prevent hanging (10ms timeout = 10000us)
    int write_result = i2c_write_timeout_us(I2C_PORT, ACCEL_ADDR, &start_reg, 1, true, 10000);
    int read_result = i2c_read_timeout_us(I2C_PORT, ACCEL_ADDR, buffer, 6, false, 10000);

    if (write_result == PICO_ERROR_GENERIC || read_result != 6) {
        // I2C timeout or error - return zeros to avoid crash
        data->x = 0;
        data->y = 0;
        data->z = 0;
        return;
    }

    data->x = (buffer[1] << 8) | buffer[0];
    data->y = (buffer[3] << 8) | buffer[2];
    data->z = (buffer[5] << 8) | buffer[4];
}

static void imu_read_mag_raw(imu_raw_data_t *data) {
    uint8_t buffer[6];
    uint8_t start_reg = OUT_X_H_M;

    // Use timeout to prevent hanging (10ms timeout = 10000us)
    int write_result = i2c_write_timeout_us(I2C_PORT, MAG_ADDR, &start_reg, 1, true, 10000);
    int read_result = i2c_read_timeout_us(I2C_PORT, MAG_ADDR, buffer, 6, false, 10000);

    if (write_result == PICO_ERROR_GENERIC || read_result != 6) {
        // I2C timeout or error - return zeros
        data->x = 0;
        data->y = 0;
        data->z = 0;
        return;
    }

    // Note: LSM303 magnetometer order is X, Z, Y
    data->x = (buffer[0] << 8) | buffer[1];
    data->z = (buffer[2] << 8) | buffer[3];
    data->y = (buffer[4] << 8) | buffer[5];
}

void imu_read_filtered(imu_data_t *data) {
    imu_raw_data_t accel_raw;
    imu_raw_data_t mag_raw;
    
    // Read raw data
    imu_read_accel_raw(&accel_raw);
    imu_read_mag_raw(&mag_raw);
    
    // Convert accelerometer to g (LSM303DLHC: ±2g range, 12-bit)
    float accel_x = (accel_raw.x / 16380.0f) - accel_offset_x;
    float accel_y = (accel_raw.y / 16380.0f) - accel_offset_y;
    float accel_z = (accel_raw.z / 16380.0f) - accel_offset_z;
    
    // Apply complementary filter (simple low-pass)
    filtered_accel_x = (FILTER_ALPHA * accel_x) + ((1.0f - FILTER_ALPHA) * filtered_accel_x);
    filtered_accel_y = (FILTER_ALPHA * accel_y) + ((1.0f - FILTER_ALPHA) * filtered_accel_y);
    filtered_accel_z = (FILTER_ALPHA * accel_z) + ((1.0f - FILTER_ALPHA) * filtered_accel_z);
    
    data->accel_x_g = filtered_accel_x;
    data->accel_y_g = filtered_accel_y;
    data->accel_z_g = filtered_accel_z;
    
    // Calculate pitch and roll from accelerometer
    data->pitch = atan2(filtered_accel_y, sqrt(filtered_accel_x * filtered_accel_x + 
                                                 filtered_accel_z * filtered_accel_z)) * 180.0f / M_PI;
    data->roll = atan2(-filtered_accel_x, filtered_accel_z) * 180.0f / M_PI;
    
    // Calculate heading from magnetometer (simple 2D heading)
    if (mag_raw.x != 0 || mag_raw.y != 0) {
        float heading_rad = atan2(mag_raw.y, mag_raw.x);
        data->heading = heading_rad * 180.0f / M_PI;
        
        // Normalize to 0-360
        if (data->heading < 0) {
            data->heading += 360.0f;
        }
        
        current_heading = data->heading;
        data->data_valid = true;
    } else {
        data->heading = current_heading;
        data->data_valid = false;
    }
}

void imu_calibrate() {
    printf("Calibrating IMU... Keep robot still and level!\n");
    
    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;
    const int samples = 100;
    
    for (int i = 0; i < samples; i++) {
        imu_raw_data_t accel_raw;
        imu_read_accel_raw(&accel_raw);
        
        sum_x += accel_raw.x / 16380.0f;
        sum_y += accel_raw.y / 16380.0f;
        sum_z += accel_raw.z / 16380.0f;
        
        sleep_ms(10);
    }
    
    accel_offset_x = sum_x / samples;
    accel_offset_y = sum_y / samples;
    accel_offset_z = (sum_z / samples) - 1.0f; // Z should be 1g when level
    
    printf("Calibration complete!\n");
    printf("Offsets: X=%.3f, Y=%.3f, Z=%.3f\n", 
           accel_offset_x, accel_offset_y, accel_offset_z);
}

float imu_get_heading_change() {
    float change = current_heading - last_heading;
    
    // Handle 360° wraparound
    if (change > 180.0f) change -= 360.0f;
    if (change < -180.0f) change += 360.0f;
    
    last_heading = current_heading;
    return change;
}

void imu_reset_heading() {
    current_heading = 0.0f;
    last_heading = 0.0f;
}

float imu_get_yaw(void) {
    // If we haven't read the IMU recently, do a quick read now
    static uint32_t last_read_time = 0;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    
    if (now - last_read_time > 10) { // Read if more than 10ms old
        imu_data_t data;
        imu_read_filtered(&data);
        last_read_time = now;
    }
    
    return current_heading;
}

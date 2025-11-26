#ifndef MQTT_TELEMETRY_H
#define MQTT_TELEMETRY_H

#include "pico/stdlib.h"
#include <stdbool.h>

// WiFi credentials
#define WIFI_SSID "weixuan"             // 2.4GHz, WPA2-Personal (Pico W compatible!)
#define WIFI_PASSWORD "weixuan0307"     // Network password

// MQTT broker settings - Your PC's IP on this network
#define MQTT_BROKER_IP "172.20.10.10"   // Your PC's IP where Mosquitto is running
#define MQTT_BROKER_PORT 1883
#define MQTT_CLIENT_ID "robot_demo1"

// MQTT topics
#define MQTT_TOPIC_SPEED "robot/telemetry/speed"
#define MQTT_TOPIC_DISTANCE "robot/telemetry/distance"
#define MQTT_TOPIC_HEADING "robot/telemetry/heading"
#define MQTT_TOPIC_IMU_RAW "robot/telemetry/imu/raw"
#define MQTT_TOPIC_IMU_FILTERED "robot/telemetry/imu/filtered"
#define MQTT_TOPIC_STATE "robot/state"

// Initialize WiFi and MQTT
bool mqtt_init();

// Check if connected
bool mqtt_is_connected();

// Publish telemetry data
void mqtt_publish_speed(float left_speed, float right_speed);
void mqtt_publish_distance(float distance_cm);
void mqtt_publish_heading(float heading);
void mqtt_publish_imu_raw(float x, float y, float z);
void mqtt_publish_imu_filtered(float pitch, float roll, float heading);
void mqtt_publish_state(const char *state);

// Generic publish function (for custom topics) - renamed to avoid LWIP conflict
void mqtt_publish_custom(const char *topic, const char *message);

// Keep connection alive (call periodically)
void mqtt_loop();

#endif

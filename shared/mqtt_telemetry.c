#include "mqtt_telemetry.h"
#include "pico/cyw43_arch.h"
#include "lwip/apps/mqtt.h"
#include "lwip/dns.h"
#include <stdio.h>
#include <string.h>

// MQTT client instance
static mqtt_client_t *mqtt_client = NULL;
static bool is_connected = false;
static ip_addr_t mqtt_ip;

// Connection callback
static void mqtt_connection_cb(mqtt_client_t *client, void *arg, mqtt_connection_status_t status) {
    if (status == MQTT_CONNECT_ACCEPTED) {
        printf("✓ MQTT connected to broker\n");
        is_connected = true;
    } else {
        printf("✗ MQTT connection failed, status: %d\n", status);
        is_connected = false;
    }
}

// Incoming publish callback (not used but required)
static void mqtt_incoming_publish_cb(void *arg, const char *topic, u32_t tot_len) {
    // Not subscribing to anything in Demo 1
}

// Incoming data callback (not used but required)
static void mqtt_incoming_data_cb(void *arg, const u8_t *data, u16_t len, u8_t flags) {
    // Not subscribing to anything in Demo 1
}

bool mqtt_init() {
    printf("\n=== WiFi & MQTT Initialization ===\n");
    
    // Initialize WiFi
    printf("[1/5] Initializing WiFi chip...\n");
    if (cyw43_arch_init()) {
        printf("✗ Failed to initialize WiFi chip\n");
        return false;
    }
    printf("✓ WiFi chip initialized\n");
    
    cyw43_arch_enable_sta_mode();
    printf("[2/5] Connecting to WiFi: %s...\n", WIFI_SSID);
    printf("      Using WPA2-AES-PSK authentication\n");
    
    // Connect to WiFi with WPA2 (compatible with "yiheng" network)
    int wifi_result = cyw43_arch_wifi_connect_timeout_ms(
        WIFI_SSID, 
        WIFI_PASSWORD, 
        CYW43_AUTH_WPA2_AES_PSK,  // WPA2-Personal
        20000  // 20 second timeout
    );
    
    if (wifi_result != 0) {
        printf("✗ WiFi connection failed (error: %d)\n", wifi_result);
        printf("  Possible causes:\n");
        printf("  - Wrong password\n");
        printf("  - Router too far / weak signal\n");
        printf("  - Network is 5GHz (Pico W needs 2.4GHz)\n");
        return false;
    }
    
    printf("✓ WiFi connected!\n");
    
    // Print IP address
    printf("[3/5] Getting IP address...\n");
    extern cyw43_t cyw43_state;
    uint32_t ip = cyw43_state.netif[0].ip_addr.addr;
    printf("✓ Robot IP: %d.%d.%d.%d\n", 
           ip & 0xFF, (ip >> 8) & 0xFF, (ip >> 16) & 0xFF, (ip >> 24) & 0xFF);
    printf("  Broker IP: %s\n", MQTT_BROKER_IP);
    
    // Parse MQTT broker IP
    printf("[4/5] Parsing MQTT broker IP...\n");
    if (!ipaddr_aton(MQTT_BROKER_IP, &mqtt_ip)) {
        printf("✗ Invalid MQTT broker IP address\n");
        return false;
    }
    printf("✓ Broker IP parsed successfully\n");
    
    // Create MQTT client
    printf("[5/5] Creating MQTT client...\n");
    mqtt_client = mqtt_client_new();
    if (mqtt_client == NULL) {
        printf("✗ Failed to create MQTT client\n");
        return false;
    }
    printf("✓ MQTT client created\n");
    
    printf("Connecting to MQTT broker: %s:%d...\n", MQTT_BROKER_IP, MQTT_BROKER_PORT);
    
    // MQTT client info
    struct mqtt_connect_client_info_t ci;
    memset(&ci, 0, sizeof(ci));
    ci.client_id = MQTT_CLIENT_ID;
    ci.keep_alive = 30;  // Reduced from 60 to 30 seconds for more responsive keepalive
    
    // Connect to MQTT broker
    err_t err = mqtt_client_connect(
        mqtt_client,
        &mqtt_ip,
        MQTT_BROKER_PORT,
        mqtt_connection_cb,
        NULL,
        &ci
    );
    
    if (err != ERR_OK) {
        printf("✗ MQTT connection request failed (error: %d)\n", err);
        return false;
    }
    
    // Wait for connection (with timeout)
    int timeout = 50; // 5 seconds (100ms intervals)
    while (!is_connected && timeout > 0) {
        cyw43_arch_poll();
        sleep_ms(100);
        timeout--;
    }
    
    if (!is_connected) {
        printf("✗ MQTT connection timeout\n");
        printf("  Check broker IP and ensure MQTT broker is running\n");
        return false;
    }
    
    // Publish initial state
    mqtt_publish_state("initialized");
    
    printf("✓ MQTT telemetry ready!\n\n");
    return true;
}

bool mqtt_is_connected() {
    return is_connected;
}

void mqtt_publish_speed(float left_speed, float right_speed) {
    if (!is_connected) return;
    
    char payload[64];
    snprintf(payload, sizeof(payload), "{\"left\":%.2f,\"right\":%.2f,\"avg\":%.2f}", 
             left_speed, right_speed, (left_speed + right_speed) / 2.0f);
    
    mqtt_publish(mqtt_client, MQTT_TOPIC_SPEED, payload, strlen(payload), 0, 0, NULL, NULL);
}

void mqtt_publish_distance(float distance_cm) {
    if (!is_connected) return;
    
    char payload[32];
    snprintf(payload, sizeof(payload), "%.2f", distance_cm);
    
    mqtt_publish(mqtt_client, MQTT_TOPIC_DISTANCE, payload, strlen(payload), 0, 0, NULL, NULL);
}

void mqtt_publish_heading(float heading) {
    if (!is_connected) return;
    
    char payload[32];
    snprintf(payload, sizeof(payload), "%.2f", heading);
    
    mqtt_publish(mqtt_client, MQTT_TOPIC_HEADING, payload, strlen(payload), 0, 0, NULL, NULL);
}

void mqtt_publish_imu_raw(float x, float y, float z) {
    if (!is_connected) return;
    
    char payload[64];
    snprintf(payload, sizeof(payload), "{\"x\":%.3f,\"y\":%.3f,\"z\":%.3f}", x, y, z);
    
    mqtt_publish(mqtt_client, MQTT_TOPIC_IMU_RAW, payload, strlen(payload), 0, 0, NULL, NULL);
}

void mqtt_publish_imu_filtered(float pitch, float roll, float heading) {
    if (!is_connected) return;
    
    char payload[64];
    snprintf(payload, sizeof(payload), "{\"pitch\":%.1f,\"roll\":%.1f,\"heading\":%.1f}", 
             pitch, roll, heading);
    
    mqtt_publish(mqtt_client, MQTT_TOPIC_IMU_FILTERED, payload, strlen(payload), 0, 0, NULL, NULL);
}

void mqtt_publish_state(const char *state) {
    if (!is_connected) return;
    
    mqtt_publish(mqtt_client, MQTT_TOPIC_STATE, state, strlen(state), 0, 0, NULL, NULL);
}

// Generic publish function for custom topics (renamed to avoid LWIP conflict)
void mqtt_publish_custom(const char *topic, const char *message) {
    if (!is_connected || mqtt_client == NULL) return;
    
    mqtt_publish(mqtt_client, topic, message, strlen(message), 0, 0, NULL, NULL);
}

void mqtt_loop() {
    if (mqtt_client != NULL) {
        cyw43_arch_poll();  // Keep WiFi/MQTT stack alive
    }
}

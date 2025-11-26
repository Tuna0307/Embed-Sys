# Demo 3: Obstacle Detection + Avoidance
# This file is included by the root CMakeLists.txt

# Add executable - SIMPLE VERSION (no servo, no complex avoidance)
add_executable(demo3_obstacle_avoidance
    main.c
    ../shared/motor_module.c
    ../shared/ir_sensor_module.c
    ../shared/imu_module.c
    ../shared/mqtt_telemetry.c
    ../shared/ultrasonic_module.c
    ../shared/servo_module.c
)

# Include directories
target_include_directories(demo3_obstacle_avoidance PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../shared
)

# Link libraries (SAME AS DEMO 2)
target_link_libraries(demo3_obstacle_avoidance
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
    hardware_adc
    hardware_pwm
    hardware_i2c
    hardware_gpio
    pico_lwip_mqtt
)

# Enable USB output, disable UART output
pico_enable_stdio_usb(demo3_obstacle_avoidance 1)
pico_enable_stdio_uart(demo3_obstacle_avoidance 0)

# Create map/bin/hex/uf2 files
pico_add_extra_outputs(demo3_obstacle_avoidance)

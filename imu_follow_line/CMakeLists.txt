# Demo 3: Obstacle Detection + Avoidance
# This file is included by the root CMakeLists.txt

# Add executable - SIMPLE VERSION (no servo, no complex avoidance)
add_executable(imu_follow_line
    main.c
    pid_controller.c
    ../shared/motor_module.c
    ../shared/ir_sensor_module.c
    ../shared/imu_module.c
    ../shared/mqtt_telemetry.c
    ../shared/ultrasonic/ultrasonic.c
    ../shared/ultrasonic/obstacle_detector.c
    ../shared/servo_module.c
)

# Include directories
target_include_directories(imu_follow_line PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../shared
    ${CMAKE_CURRENT_LIST_DIR}/../shared/ultrasonic
)

# Link libraries (SAME AS DEMO 2)
target_link_libraries(imu_follow_line
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
    hardware_adc
    hardware_pwm
    hardware_i2c
    hardware_gpio
    pico_lwip_mqtt
)

# Enable USB output, disable UART output
pico_enable_stdio_usb(imu_follow_line 1)
pico_enable_stdio_uart(imu_follow_line 0)

# Create map/bin/hex/uf2 files
pico_add_extra_outputs(imu_follow_line)

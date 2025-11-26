# Demo 3: Obstacle Detection + Avoidance
# This file is included by the root CMakeLists.txt

# Add executable - SIMPLE VERSION (no avoidance)
add_executable(final_demo_v1
    main.c
    ../shared/motor_module.c
    ../shared/ir_sensor_module.c
    ../shared/imu_module.c
    ../shared/mqtt_telemetry.c
    ../shared/ultrasonic/ultrasonic.c
    ../shared/ultrasonic/obstacle_detector.c
    ../shared/servo_module.c

    config.h
    pid_controller.h
    pid_controller.c
)

# Include directories
target_include_directories(final_demo_v1 PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../shared
    ${CMAKE_CURRENT_LIST_DIR}/../shared/ultrasonic
)

# Link libraries
target_link_libraries(final_demo_v1
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
    hardware_adc
    hardware_pwm
    hardware_i2c
    hardware_gpio
    pico_lwip_mqtt
)

# Enable USB output, disable UART output
pico_enable_stdio_usb(final_demo_v1 1)
pico_enable_stdio_uart(final_demo_v1 0)

# Create map/bin/hex/uf2 files
pico_add_extra_outputs(final_demo_v1)
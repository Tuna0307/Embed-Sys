# Test executables
# This file is included by the root CMakeLists.txt

# Ultrasonic test - SIMPLE VERSION (no servo, no complex avoidance)
add_executable(test
    main.c
    ../shared/motor_module.c
    ../shared/ir_sensor_module.c
    ../shared/imu_module.c
    ../shared/mqtt_telemetry.c
    ../shared/ultrasonic/ultrasonic.c
    ../shared/ultrasonic/obstacle_detector.c
    ../shared/ultrasonic/display.c
    ../shared/servo_module.c
)

# Include directories
target_include_directories(test PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../shared
)

# Link libraries
target_link_libraries(test
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
    hardware_adc
    hardware_pwm
    hardware_i2c
    hardware_gpio
    pico_lwip_mqtt
)

# Enable USB output, disable UART output
pico_enable_stdio_usb(test 1)
pico_enable_stdio_uart(test 0)

# Create map/bin/hex/uf2 files
pico_add_extra_outputs(test)
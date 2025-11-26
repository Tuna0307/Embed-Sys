# Demo 1: Basic Motion & IMU Integration
# This file is included by the root CMakeLists.txt

add_executable(robot_demo1
    main.c
    pid_controller.c
    ../shared/motor_module.c
    ../shared/imu_module.c
    ../shared/mqtt_telemetry.c
)

# Add shared and current directory to include path
target_include_directories(robot_demo1 PRIVATE 
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../shared
)

# Pull in common dependencies
target_link_libraries(robot_demo1
    pico_stdlib
    hardware_pwm
    hardware_gpio
    hardware_i2c
    hardware_adc
    pico_cyw43_arch_lwip_threadsafe_background
    pico_lwip_mqtt
)

# Enable USB output, disable UART output
pico_enable_stdio_usb(robot_demo1 1)
pico_enable_stdio_uart(robot_demo1 0)

# Create map/bin/hex/uf2 files
pico_add_extra_outputs(robot_demo1)

# Print memory usage
add_custom_command(TARGET robot_demo1 POST_BUILD
    COMMAND ${CMAKE_SIZE_UTIL} $<TARGET_FILE:robot_demo1>
)

# Final Project Demo
# This file is included by the root CMakeLists.txt

# Add executable
add_executable(final_project_demo
    main.c
    ../shared/barcode_decoder.c
    ../shared/motor_module.c
    ../shared/ir_sensor_module.c
    ../shared/imu_module.c
    ../shared/mqtt_telemetry.c
)

# Include directories
target_include_directories(final_project_demo PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../shared
)

# Link libraries
target_link_libraries(final_project_demo
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
    hardware_adc
    hardware_pwm
    hardware_i2c
    hardware_gpio
    pico_lwip_mqtt
)

# Enable USB output, disable UART output
pico_enable_stdio_usb(final_project_demo 1)
pico_enable_stdio_uart(final_project_demo 0)

# Create map/bin/hex/uf2 files
pico_add_extra_outputs(final_project_demo)

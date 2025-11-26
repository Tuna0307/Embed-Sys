# Demo 2: Line Following + Barcode Navigation
# This file is included by the root CMakeLists.txt

# Add executable
add_executable(demo2_line_barcode
    main.c
    barcode_decoder.c
    ../shared/motor_module.c
    ../shared/ir_sensor_module.c
    ../shared/imu_module.c
    ../shared/mqtt_telemetry.c
)

# Include directories
target_include_directories(demo2_line_barcode PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../shared
)

# Link libraries
target_link_libraries(demo2_line_barcode
    pico_stdlib
    pico_cyw43_arch_lwip_threadsafe_background
    hardware_adc
    hardware_pwm
    hardware_i2c
    hardware_gpio
    pico_lwip_mqtt
)

# Enable USB output, disable UART output
pico_enable_stdio_usb(demo2_line_barcode 1)
pico_enable_stdio_uart(demo2_line_barcode 0)

# Create map/bin/hex/uf2 files
pico_add_extra_outputs(demo2_line_barcode)

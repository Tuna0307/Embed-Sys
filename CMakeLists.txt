# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
cmake_minimum_required(VERSION 3.13)

# Set board type to Pico W BEFORE including SDK
set(PICO_BOARD pico_w CACHE STRING "Board type")

# Pull in SDK (must be after PICO_BOARD)
include(pico_sdk_import.cmake)

project(robotic_car_project C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Initialize the SDK
pico_sdk_init()

# Add demo subdirectories
# Uncomment the demos you want to build

# Demo 1: Basic Motion & IMU Integration (WORKING ✅)
if (NOT PICO_NO_HARDWARE)
    add_subdirectory(demo1_basic_motion)
endif ()

# Demo 2: Line Following + Barcode Navigation (WORKING ✅)
if (NOT PICO_NO_HARDWARE)
    add_subdirectory(demo2_line_barcode)
endif ()

# Demo 3: Obstacle Detection & Avoidance (NEW ✨)
if (NOT PICO_NO_HARDWARE)
    add_subdirectory(demo3_obstacle_avoidance)
    add_subdirectory(demo3_v2)
    add_subdirectory(test)
    add_subdirectory(demo3_v3)
    add_subdirectory(imu_follow_line)
    add_subdirectory(test_obstacle)
    add_subdirectory(final_demo_v1)
    add_subdirectory("Final Project Demo")
endif ()

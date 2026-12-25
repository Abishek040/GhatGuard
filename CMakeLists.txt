cmake_minimum_required(VERSION 3.13)

# Prefer environment PICO_SDK_PATH, otherwise fall back to third_party/pico-sdk
if(NOT DEFINED ENV{PICO_SDK_PATH} AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/pico-sdk/pico_sdk_init.cmake")
    set(ENV{PICO_SDK_PATH} "${CMAKE_CURRENT_SOURCE_DIR}/third_party/pico-sdk")
endif()

# Explicitly target original Raspberry Pi Pico H (RP2040), NOT Pico 2 (RP2350)
set(PICO_BOARD pico CACHE STRING "Target board")

include("${CMAKE_CURRENT_SOURCE_DIR}/third_party/pico-sdk/external/pico_sdk_import.cmake")

project(GhatGuard C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_subdirectory(firmware)

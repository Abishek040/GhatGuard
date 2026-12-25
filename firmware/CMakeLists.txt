set(GG_COMMON_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/main.c
    ${CMAKE_CURRENT_SOURCE_DIR}/core/protocol/gg_packet.c
    ${CMAKE_CURRENT_SOURCE_DIR}/core/collision/gg_collision.c
    ${CMAKE_CURRENT_SOURCE_DIR}/core/simulation/gg_sim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/lora_sx1278/sx1278.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/gps_neo6m/neo6m.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/imu_mpu6050/mpu6050.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/oled_ssd1306/ssd1306.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/io_warning/io_warning.c
)

set(GG_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/config
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core/protocol
    ${CMAKE_CURRENT_SOURCE_DIR}/core/collision
    ${CMAKE_CURRENT_SOURCE_DIR}/core/simulation
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/lora_sx1278
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/gps_neo6m
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/imu_mpu6050
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/oled_ssd1306
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/io_warning
)

function(add_ghatguard_node TARGET_NAME VEHICLE_ID_NUM)
    add_executable(${TARGET_NAME} ${GG_COMMON_SOURCES})
    target_include_directories(${TARGET_NAME} PRIVATE ${GG_INCLUDE_DIRS})
    target_compile_definitions(${TARGET_NAME} PRIVATE GG_VEHICLE_ID=${VEHICLE_ID_NUM})
    target_compile_options(${TARGET_NAME} PRIVATE -Wall -Wextra -Wshadow -Wno-unused-parameter)

    target_link_libraries(${TARGET_NAME}
        pico_stdlib
        hardware_spi
        hardware_i2c
        hardware_uart
        hardware_gpio
        hardware_watchdog
        m
    )

    # Enable USB CDC serial console and disable default UART0 stdio
    pico_enable_stdio_usb(${TARGET_NAME} 1)
    pico_enable_stdio_uart(${TARGET_NAME} 0)

    pico_add_extra_outputs(${TARGET_NAME})
endfunction()

# Build both reusable node images from the exact same firmware source
add_ghatguard_node(ghatguard_vehicle_a 1)
add_ghatguard_node(ghatguard_vehicle_b 2)

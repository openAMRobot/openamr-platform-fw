cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME OpenAMRobot)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Clock source of the board: empty keeps the default of Config/oamr_clock_config.h
# (the 8 MHz ST-LINK MCO). X3_25MHZ builds for the 25 MHz crystal X3 (hardware
# change, docs/hardware/stm32h723/clock-source-x3.md). Applies to the HAL too,
# which reads HSE_VALUE from the same header, so it is set before any target.
set(OAMR_HSE_SOURCE "" CACHE STRING "HSE source: empty (default, STLINK_MCO_8MHZ) or X3_25MHZ")
set_property(CACHE OAMR_HSE_SOURCE PROPERTY STRINGS "" STLINK_MCO_8MHZ X3_25MHZ)
if(OAMR_HSE_SOURCE)
    if(NOT OAMR_HSE_SOURCE MATCHES "^(STLINK_MCO_8MHZ|X3_25MHZ)$")
        message(FATAL_ERROR "OAMR_HSE_SOURCE must be empty, STLINK_MCO_8MHZ or X3_25MHZ, not '${OAMR_HSE_SOURCE}'")
    endif()
    add_compile_definitions(OAMR_HSE_SOURCE=OAMR_HSE_SOURCE_${OAMR_HSE_SOURCE})
    message(STATUS "HSE source: ${OAMR_HSE_SOURCE}")
endif()

# The micro-ROS UART of the image: empty or BENCH (USART3 through the ST-LINK VCP, the default) or ROBOT (UART9 on PD14
# and PD15, wired to the reComputer UART header). Config/oamr_board_config.h, OAMR_MICROROS_UART.
set(OAMR_MICROROS_UART "" CACHE STRING "micro-ROS UART: empty (default, BENCH) or ROBOT")
set_property(CACHE OAMR_MICROROS_UART PROPERTY STRINGS "" BENCH ROBOT)
if(OAMR_MICROROS_UART)
    if(NOT OAMR_MICROROS_UART MATCHES "^(BENCH|ROBOT)$")
        message(FATAL_ERROR "OAMR_MICROROS_UART must be empty, BENCH or ROBOT, not '${OAMR_MICROROS_UART}'")
    endif()
    add_compile_definitions(OAMR_MICROROS_UART=OAMR_MICROROS_UART_${OAMR_MICROROS_UART})
    message(STATUS "micro-ROS UART: ${OAMR_MICROROS_UART}")
endif()

# Baud rate of the micro-ROS UART (Config/oamr_board_config.h, OAMR_MICROROS_UART_BAUD): 115200 for bring-up, 921600 once
# the link is stable. The generated init always holds 115200; the board code applies another rate at start.
set(OAMR_MICROROS_UART_BAUD "115200" CACHE STRING "micro-ROS UART baud rate: 115200, 230400, 460800 or 921600")
set_property(CACHE OAMR_MICROROS_UART_BAUD PROPERTY STRINGS 115200 230400 460800 921600)
if(NOT OAMR_MICROROS_UART_BAUD MATCHES "^(115200|230400|460800|921600)$")
    message(FATAL_ERROR "OAMR_MICROROS_UART_BAUD must be 115200, 230400, 460800 or 921600, not '${OAMR_MICROROS_UART_BAUD}'")
endif()
add_compile_definitions(OAMR_MICROROS_UART_BAUD_BUILD=${OAMR_MICROROS_UART_BAUD})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723xG_flash.ld"
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Board port and the portable modules it uses (no HAL in firmware/)
set(OAMR_REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../..)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    App/Src/board_boot.c
    App/Src/board_clock.c
    App/Src/board_debug.c
    App/Src/board_io.c
    App/Src/board_loop.c
    App/Src/board_sense.c
    App/Src/board_transport.c
    App/Src/board_watchdog.c
    App/Src/stm32h7_reset_flags.c
    ${OAMR_REPO_ROOT}/firmware/timebase/src/tick_clock.c
    ${OAMR_REPO_ROOT}/firmware/battery_monitor/src/adc_divider.c
    ${OAMR_REPO_ROOT}/firmware/battery_monitor/src/adc_average.c
    ${OAMR_REPO_ROOT}/firmware/safety_io/src/output_safe_state.c
    ${OAMR_REPO_ROOT}/firmware/safety_io/src/reset_cause.c
    ${OAMR_REPO_ROOT}/firmware/safety_io/src/debounce.c
    ${OAMR_REPO_ROOT}/firmware/safety_io/src/loop_gate.c
    ${OAMR_REPO_ROOT}/firmware/transport/src/byte_ring.c
    ${OAMR_REPO_ROOT}/firmware/transport/src/uart_rx.c
)

# The board files are not matched by the CI warning filter for Core/ and
# firmware/ paths, so build them with warnings as errors here.
set_source_files_properties(
    App/Src/board_boot.c App/Src/board_clock.c App/Src/board_debug.c App/Src/board_io.c App/Src/board_loop.c
    App/Src/board_sense.c App/Src/board_transport.c App/Src/board_watchdog.c App/Src/stm32h7_reset_flags.c
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    App/Inc
    Config
    ${OAMR_REPO_ROOT}/firmware/common/include
    ${OAMR_REPO_ROOT}/firmware/timebase/include
    ${OAMR_REPO_ROOT}/firmware/battery_monitor/include
    ${OAMR_REPO_ROOT}/firmware/safety_io/include
    ${OAMR_REPO_ROOT}/firmware/transport/include
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_can_board_tests LANGUAGES C)

option(OAMR_SANITIZE "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ON)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    if(OAMR_SANITIZE)
        add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all
                            -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

enable_testing()

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
set(BOARD "${REPO_ROOT}/boards/stm32/OpenAMRobot")

# The board's own CAN files (App/Src/board_can.c, board_can2.c, board_fdcan_rx.c), compiled for the host against a model of the two FDCAN controllers (fake_fdcan.c): the real
# transmit tracker and the real motion supervisor on top. The vendor HAL is replaced by stubs/stm32h7xx_hal.h.
set(INCLUDES
    "${CMAKE_CURRENT_SOURCE_DIR}/stubs"
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    ${BOARD}/App/Inc
    ${BOARD}/Config
    ${REPO_ROOT}/firmware/transport/include
    ${REPO_ROOT}/firmware/canopen/include
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/timebase/include
    ${REPO_ROOT}/firmware/bms_daly/include
    ${REPO_ROOT}/firmware/battery_monitor/include
    ${REPO_ROOT}/firmware/base_status/include
    ${REPO_ROOT}/firmware/safety_io/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${REPO_ROOT}/firmware/motion_safety/include
    ${REPO_ROOT}/firmware/lift_link/include) # board_can.c includes board_can3.h, which includes oamr/lift_tx.h (lane H)

add_library(oamr_can_board STATIC
    ${BOARD}/App/Src/board_can.c
    ${BOARD}/App/Src/board_can2.c
    ${BOARD}/App/Src/board_fdcan_rx.c
    ${REPO_ROOT}/firmware/transport/src/can_tx_tracker.c
    ${REPO_ROOT}/firmware/transport/src/fdcan_rx.c
    ${REPO_ROOT}/firmware/motion_safety/src/motion_supervisor.c
    fake_fdcan.c
    fake_lift_bus.c)
target_include_directories(oamr_can_board PUBLIC ${INCLUDES})
# The decoder of the receive element is the real one; the model takes the element off its FIFO when the firmware has read it.
set_source_files_properties(${BOARD}/App/Src/board_fdcan_rx.c PROPERTIES COMPILE_DEFINITIONS "oamr_fdcan_rx_decode=oamr_fdcan_rx_decode_modelled")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_can_board PRIVATE -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes)
endif()

function(oamr_add_can_board_test target)
    add_executable(${target} ${target}.c)
    target_link_libraries(${target} PRIVATE oamr_can_board)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

oamr_add_can_board_test(test_board_can_order)
oamr_add_can_board_test(test_board_can_start)
oamr_add_can_board_test(test_board_can3_isolation)
oamr_add_can_board_test(test_board_can_episodes)

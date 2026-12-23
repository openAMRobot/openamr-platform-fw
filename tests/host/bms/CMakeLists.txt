# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_bms_tests LANGUAGES C)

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

# The Daly BMS decoder and the FW-6 low-battery rule: pure C11, no HAL, no clock.
add_library(oamr_bms STATIC
    ${REPO_ROOT}/firmware/bms_daly/src/bms_daly.c
    ${REPO_ROOT}/firmware/battery_monitor/src/battery_fw6.c
)
target_include_directories(oamr_bms PUBLIC
    ${REPO_ROOT}/firmware/bms_daly/include
    ${REPO_ROOT}/firmware/battery_monitor/include
    ${REPO_ROOT}/firmware/common/include
)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_bms PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow
                           -Wstrict-prototypes -Wpedantic)
endif()

function(oamr_add_bms_test target)
    add_executable(${target} ${target}.c)
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_link_libraries(${target} PRIVATE oamr_bms)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow
                               -Wstrict-prototypes -Wpedantic)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

oamr_add_bms_test(test_bms_daly)
oamr_add_bms_test(test_bms_poll)
oamr_add_bms_test(test_battery_fw6)
oamr_add_bms_test(test_bms_fw6_chain)

# FW-6 into the motion supervisor (the board's wiring of board_bms_motion_inhibit()): the portable supervisor is linked into this one test only.
add_library(oamr_motion_for_bms STATIC ${REPO_ROOT}/firmware/motion_safety/src/motion_supervisor.c)
target_include_directories(oamr_motion_for_bms PUBLIC ${REPO_ROOT}/firmware/common/include ${REPO_ROOT}/firmware/motion_safety/include)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_motion_for_bms PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic)
endif()
oamr_add_bms_test(test_bms_motion_chain)
target_link_libraries(test_bms_motion_chain PRIVATE oamr_motion_for_bms)

# The board's BMS configuration header (no HAL): the defaults, the bit rate and the filter of FDCAN2.
oamr_add_bms_test(test_bms_config)
target_include_directories(test_bms_config PRIVATE
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/Config
    ${REPO_ROOT}/firmware/safety_io/include
    ${REPO_ROOT}/firmware/timebase/include
)

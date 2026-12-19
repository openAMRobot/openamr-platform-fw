# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_base_io_tests LANGUAGES C)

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

# Portable base-controller I/O modules. They include only each other and
# firmware/common (status vocabulary); no HAL, register or tick access.
add_library(oamr_base_io STATIC
    ${REPO_ROOT}/firmware/timebase/src/tick_clock.c
    ${REPO_ROOT}/firmware/battery_monitor/src/adc_divider.c
    ${REPO_ROOT}/firmware/battery_monitor/src/adc_average.c
    ${REPO_ROOT}/firmware/safety_io/src/output_safe_state.c
    ${REPO_ROOT}/firmware/safety_io/src/reset_cause.c
    ${REPO_ROOT}/firmware/safety_io/src/loop_gate.c
    ${REPO_ROOT}/firmware/safety_io/src/dry_contact.c
    ${REPO_ROOT}/firmware/safety_io/src/debounce.c
    ${REPO_ROOT}/firmware/safety_io/src/iwdg_timing.c
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Src/stm32h7_reset_flags.c
)
target_include_directories(oamr_base_io PUBLIC
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/timebase/include
    ${REPO_ROOT}/firmware/battery_monitor/include
    ${REPO_ROOT}/firmware/safety_io/include
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Inc
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/Config
)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_base_io PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()

function(oamr_add_base_io_test target)
    add_executable(${target} ${target}.c)
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_link_libraries(${target} PRIVATE oamr_base_io m)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -Wconversion
                               -Wshadow -Wstrict-prototypes -Wpedantic)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

oamr_add_base_io_test(test_tick_clock)
oamr_add_base_io_test(test_adc_divider)
oamr_add_base_io_test(test_adc_average)
oamr_add_base_io_test(test_output_safe_state)
oamr_add_base_io_test(test_reset_cause)
oamr_add_base_io_test(test_loop_gate)
oamr_add_base_io_test(test_dry_contact)
oamr_add_base_io_test(test_debounce)
oamr_add_base_io_test(test_iwdg_timing)
oamr_add_base_io_test(test_early_boot)
oamr_add_base_io_test(test_board_config)
oamr_add_base_io_test(test_ioc_contract)
target_compile_definitions(test_ioc_contract PRIVATE
    OAMR_IOC_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/OpenAMRobot.ioc"
    OAMR_MAIN_C_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/Core/Src/main.c"
    OAMR_BOARD_DIR="${REPO_ROOT}/boards/stm32/OpenAMRobot/")

add_executable(test_board_loop_clock test_board_loop_clock.c
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Src/board_loop.c)
target_include_directories(test_board_loop_clock PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${CMAKE_CURRENT_SOURCE_DIR}/stubs")
target_link_libraries(test_board_loop_clock PRIVATE oamr_base_io m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_board_loop_clock PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_board_loop_clock COMMAND test_board_loop_clock)

# The board's stdio policy (App/Src/board_stdio.c): the real file, compiled for the host.
add_executable(test_board_stdio test_board_stdio.c
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Src/board_stdio.c)
target_include_directories(test_board_stdio PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Inc")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_board_stdio PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_board_stdio COMMAND test_board_stdio)

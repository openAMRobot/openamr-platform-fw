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
oamr_add_base_io_test(test_debounce)
oamr_add_base_io_test(test_iwdg_timing)
oamr_add_base_io_test(test_early_boot)
oamr_add_base_io_test(test_board_config)
oamr_add_base_io_test(test_clock_config)
# The same file again for the 25 MHz source: the header's static asserts and the
# selected-source checks then run for it too.
add_executable(test_clock_config_x3 test_clock_config.c)
target_include_directories(test_clock_config_x3 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_clock_config_x3 PRIVATE oamr_base_io m)
target_compile_definitions(test_clock_config_x3 PRIVATE OAMR_HSE_SOURCE=OAMR_HSE_SOURCE_X3_25MHZ)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_clock_config_x3 PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow
                           -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_clock_config_x3 COMMAND test_clock_config_x3)
oamr_add_base_io_test(test_ioc_contract)
target_compile_definitions(test_ioc_contract PRIVATE
    OAMR_IOC_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/OpenAMRobot.ioc"
    OAMR_MAIN_C_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/Core/Src/main.c"
    OAMR_HAL_RCC_C_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c"
    OAMR_BOARD_DIR="${REPO_ROOT}/boards/stm32/OpenAMRobot/")
# The same two files again for the robot build (OAMR_MICROROS_UART=ROBOT, preset Release-Robot): the selected UART is UART9.
foreach(robot_test test_board_config test_ioc_contract)
    add_executable(${robot_test}_robot ${robot_test}.c)
    target_include_directories(${robot_test}_robot PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_link_libraries(${robot_test}_robot PRIVATE oamr_base_io m)
    target_compile_definitions(${robot_test}_robot PRIVATE OAMR_MICROROS_UART=OAMR_MICROROS_UART_ROBOT
                               OAMR_TEST_EXPECT_ROBOT_UART)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${robot_test}_robot PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow
                               -Wstrict-prototypes -Wpedantic)
    endif()
    add_test(NAME ${robot_test}_robot COMMAND ${robot_test}_robot)
endforeach()
target_compile_definitions(test_ioc_contract_robot PRIVATE
    OAMR_IOC_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/OpenAMRobot.ioc"
    OAMR_MAIN_C_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/Core/Src/main.c"
    OAMR_HAL_RCC_C_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c"
    OAMR_BOARD_DIR="${REPO_ROOT}/boards/stm32/OpenAMRobot/")
oamr_add_base_io_test(test_image_rules)
target_compile_definitions(test_image_rules PRIVATE
    OAMR_IOC_PATH="${REPO_ROOT}/boards/stm32/OpenAMRobot/OpenAMRobot.ioc"
    OAMR_BOARD_DIR="${REPO_ROOT}/boards/stm32/OpenAMRobot/"
    OAMR_REPO_DIR="${REPO_ROOT}/")

# The inner time guard of board_lift_poll() in App/Src/board_lift.c, the real file for the host (the stand-ins of the board are in the test).
add_executable(test_board_lift_clock_guard test_board_lift_clock_guard.c
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Src/board_lift.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_permit.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_link.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_tx.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_blocking.c
    ${REPO_ROOT}/firmware/transport/src/can_tx_tracker.c
    ${REPO_ROOT}/firmware/safety/src/base_permit.c
    ${REPO_ROOT}/firmware/safety/src/motion_interlock.c
    ${REPO_ROOT}/firmware/canopen/src/co_hb_consumer.c
    ${REPO_ROOT}/firmware/canopen/src/co_nmt_emcy.c)
target_include_directories(test_board_lift_clock_guard PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${CMAKE_CURRENT_SOURCE_DIR}/stubs"
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/base_status/include
    ${REPO_ROOT}/firmware/bms_daly/include
    ${REPO_ROOT}/firmware/transport/include
    ${REPO_ROOT}/firmware/canopen/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/motion_safety/include
    ${REPO_ROOT}/firmware/safety/include
    ${REPO_ROOT}/firmware/lift_link/include
    ${REPO_ROOT}/firmware/safety_io/include
    ${REPO_ROOT}/firmware/timebase/include
    ${REPO_ROOT}/firmware/battery_monitor/include
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Inc
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/Config)
target_link_libraries(test_board_lift_clock_guard PRIVATE m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_board_lift_clock_guard PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_board_lift_clock_guard COMMAND test_board_lift_clock_guard)

# The accessors of the shared base_stopped rule in App/Src/board_base_status.c, the real file for the host.
add_executable(test_board_base_stopped test_board_base_stopped.c
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Src/board_base_status.c
    ${REPO_ROOT}/firmware/base_status/src/base_status.c
    ${REPO_ROOT}/firmware/motion_safety/src/motion_supervisor.c
    ${REPO_ROOT}/firmware/safety/src/base_permit.c
    ${REPO_ROOT}/firmware/safety/src/motion_interlock.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_permit.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_link.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_tx.c
    ${REPO_ROOT}/firmware/transport/src/can_tx_tracker.c
    ${REPO_ROOT}/firmware/canopen/src/co_hb_consumer.c
    ${REPO_ROOT}/firmware/canopen/src/co_nmt_emcy.c)
target_include_directories(test_board_base_stopped PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${CMAKE_CURRENT_SOURCE_DIR}/stubs"
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/base_status/include
    ${REPO_ROOT}/firmware/bms_daly/include
    ${REPO_ROOT}/firmware/transport/include
    ${REPO_ROOT}/firmware/canopen/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/motion_safety/include
    ${REPO_ROOT}/firmware/safety/include
    ${REPO_ROOT}/firmware/lift_link/include
    ${REPO_ROOT}/firmware/safety_io/include
    ${REPO_ROOT}/firmware/timebase/include
    ${REPO_ROOT}/firmware/battery_monitor/include
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Inc
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/Config)
target_link_libraries(test_board_base_stopped PRIVATE m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_board_base_stopped PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_board_base_stopped COMMAND test_board_base_stopped)

add_executable(test_board_loop_clock test_board_loop_clock.c
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Src/board_loop.c)
target_include_directories(test_board_loop_clock PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${CMAKE_CURRENT_SOURCE_DIR}/stubs"
    ${REPO_ROOT}/firmware/base_status/include
    ${REPO_ROOT}/firmware/bms_daly/include
    ${REPO_ROOT}/firmware/transport/include
    ${REPO_ROOT}/firmware/canopen/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/motion_safety/include
    ${REPO_ROOT}/firmware/safety/include
    ${REPO_ROOT}/firmware/lift_link/include
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Inc)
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

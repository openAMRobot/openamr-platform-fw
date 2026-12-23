# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_drive_backend_tests LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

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

add_library(oamr_drive_all STATIC
    ${REPO_ROOT}/firmware/drive_core/src/diff_drive.c
    ${REPO_ROOT}/firmware/drive_core/src/motion_limits.c
    ${REPO_ROOT}/firmware/drive_core/src/drive_units.c
    ${REPO_ROOT}/firmware/drive_core/src/diff_odometry.c
    ${REPO_ROOT}/firmware/drive_core/src/drive_control.c
    ${REPO_ROOT}/firmware/drive/src/drive_profile.c
    ${REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_backend.c
    ${REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_pinned_table.c
    ${REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_telemetry.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_pwm_encoder_backend.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_quadrature.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_wheel_ctrl.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_output.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_lab_config.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_app.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_session.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_output_provider.c
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_test_provider.c
    ${REPO_ROOT}/firmware/canopen/src/co_sdo.c
    ${REPO_ROOT}/firmware/canopen/src/co_nmt_emcy.c
    ${REPO_ROOT}/firmware/canopen/src/co_hb_consumer.c
    ${REPO_ROOT}/firmware/canopen/src/co_upload_sched.c
    ${REPO_ROOT}/firmware/canopen/src/co_sdo_download.c
    ${REPO_ROOT}/firmware/canopen/src/config_readback.c
)
target_include_directories(oamr_drive_all PUBLIC
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/include
    ${REPO_ROOT}/firmware/canopen/include
)
target_link_libraries(oamr_drive_all PUBLIC m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_drive_all PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()

add_executable(test_zlac_backend test_zlac_backend.c)
target_include_directories(test_zlac_backend PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_zlac_backend PRIVATE oamr_drive_all)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_zlac_backend PRIVATE -Wall -Wextra -Werror -Wshadow
                           -Wstrict-prototypes -Wno-float-equal)
endif()
add_test(NAME test_zlac_backend COMMAND test_zlac_backend)

add_executable(test_zlac_config_seq test_zlac_config_seq.c)
target_include_directories(test_zlac_config_seq PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_zlac_config_seq PRIVATE oamr_drive_all)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_zlac_config_seq PRIVATE -Wall -Wextra -Werror -Wshadow
                           -Wstrict-prototypes -Wno-float-equal)
endif()
add_test(NAME test_zlac_config_seq COMMAND test_zlac_config_seq)

add_executable(test_zlac_extra_pins test_zlac_extra_pins.c)
target_include_directories(test_zlac_extra_pins PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_zlac_extra_pins PRIVATE oamr_drive_all)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_zlac_extra_pins PRIVATE -Wall -Wextra -Werror -Wshadow
                           -Wstrict-prototypes -Wno-float-equal)
endif()
add_test(NAME test_zlac_extra_pins COMMAND test_zlac_extra_pins)

foreach(t test_zd_quadrature test_zd_wheel_ctrl test_zd_output test_zd_backend
        test_zd_output_integrity test_zd_readiness test_zd_inputs test_zd_session)
    add_executable(${t} ${t}.c)
    target_include_directories(${t} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_link_libraries(${t} PRIVATE oamr_drive_all)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${t} PRIVATE -Wall -Wextra -Werror -Wshadow
                               -Wstrict-prototypes -Wno-float-equal)
    endif()
    add_test(NAME ${t} COMMAND ${t})
endforeach()
add_executable(test_teensy_board
    ../teensy/test_teensy_board.cpp
    ${REPO_ROOT}/boards/teensy_4_0/portable_zd/teensy_zd_board.cpp)
target_include_directories(test_teensy_board PRIVATE
    ../common ../teensy ${REPO_ROOT}/boards/teensy_4_0/portable_zd)
target_link_libraries(test_teensy_board PRIVATE oamr_drive_all)
target_compile_definitions(test_teensy_board PRIVATE OAMR_TEENSY_HOST_TEST=1)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_teensy_board PRIVATE -Wall -Wextra -Werror -Wshadow -Wpedantic
                           -Wno-missing-field-initializers)
    if(OAMR_SANITIZE)
        target_compile_options(test_teensy_board PRIVATE -fsanitize=address,undefined
                                -fno-sanitize-recover=all -fno-omit-frame-pointer)
        target_link_options(test_teensy_board PRIVATE -fsanitize=address,undefined)
    endif()
endif()
add_test(NAME test_teensy_board COMMAND test_teensy_board)

# fix3.2 item 2: the base adapter with every motor output at safe level LOW
# (direction run level HIGH, active-high interface), HIGH and HIGH-Z (run
# level LOW). The default build is the direct ZBLD wiring: FWD/REV HIGH-Z
# off and LOW (open drain) run, PWM safe LOW.
foreach(v LOW HIGH HIGHZ)
    set(t test_teensy_board_safe_${v})
    add_executable(${t}
        ../teensy/test_teensy_board.cpp
        ${REPO_ROOT}/boards/teensy_4_0/portable_zd/teensy_zd_board.cpp)
    target_include_directories(${t} PRIVATE
        ../common ../teensy ${REPO_ROOT}/boards/teensy_4_0/portable_zd)
    target_link_libraries(${t} PRIVATE oamr_drive_all)
    target_compile_definitions(${t} PRIVATE OAMR_TEENSY_HOST_TEST=1)
    foreach(o LEFT_PWM LEFT_FWD LEFT_REV RIGHT_PWM RIGHT_FWD RIGHT_REV)
        target_compile_definitions(${t} PRIVATE OAMR_SAFE_${o}=OAMR_SAFE_${v})
    endforeach()
    if(v STREQUAL "LOW")
        target_compile_definitions(${t} PRIVATE OAMR_ZD_DIR_ACTIVE_LEVEL=1)
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${t} PRIVATE -Wall -Wextra -Werror -Wshadow -Wpedantic
                               -Wno-missing-field-initializers)
        if(OAMR_SANITIZE)
            target_compile_options(${t} PRIVATE -fsanitize=address,undefined
                                    -fno-sanitize-recover=all -fno-omit-frame-pointer)
            target_link_options(${t} PRIVATE -fsanitize=address,undefined)
        endif()
    endif()
    add_test(NAME ${t} COMMAND ${t})
endforeach()

# Foreground I/O budget and telemetry deferral of the Teensy sketch (T3).
add_executable(test_teensy_budget ../teensy/test_teensy_budget.c)
target_include_directories(test_teensy_budget PRIVATE
    ../common ${REPO_ROOT}/boards/teensy_4_0/portable_zd)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_teensy_budget PRIVATE -Wall -Wextra -Werror -Wshadow
                           -Wstrict-prototypes -Wconversion -Wpedantic)
endif()
add_test(NAME test_teensy_budget COMMAND test_teensy_budget)

# Option B no-output trace for review (prints the adapter log; not a test).
add_executable(zd_no_output_trace zd_no_output_trace.c)
target_link_libraries(zd_no_output_trace PRIVATE oamr_drive_all m)

add_library(oamr_board_drive_cfg STATIC
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Src/board_drive_cfg.c
)
target_include_directories(oamr_board_drive_cfg PUBLIC
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/App/Inc
    ${REPO_ROOT}/boards/stm32/OpenAMRobot/Config
)
target_link_libraries(oamr_board_drive_cfg PUBLIC oamr_drive_all)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_board_drive_cfg PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()

# The board's configuration of the ZLAC backend (board_drive_cfg.c) against a simulated drive.
add_executable(test_board_drive_cfg test_board_drive_cfg.c)
target_include_directories(test_board_drive_cfg PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_board_drive_cfg PRIVATE oamr_board_drive_cfg)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_board_drive_cfg PRIVATE -Wall -Wextra -Werror -Wshadow
                           -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_board_drive_cfg COMMAND test_board_drive_cfg)

add_executable(test_zlac_readback_pause test_zlac_readback_pause.c)
target_include_directories(test_zlac_readback_pause PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_zlac_readback_pause PRIVATE oamr_drive_all)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_zlac_readback_pause PRIVATE -Wall -Wextra -Werror -Wshadow
                           -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_zlac_readback_pause COMMAND test_zlac_readback_pause)

add_executable(test_zlac_hb_fallback test_zlac_hb_fallback.c)
target_include_directories(test_zlac_hb_fallback PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_zlac_hb_fallback PRIVATE oamr_drive_all)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_zlac_hb_fallback PRIVATE -Wall -Wextra -Werror -Wshadow
                           -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_zlac_hb_fallback COMMAND test_zlac_hb_fallback)

# The timeout ceilings of Config/oamr_drive_config.h (register CMD-VEL-TIMEOUT 200 ms, HOST-HEARTBEAT-TIMEOUT 500 ms):
# the defaults and the ceilings compile, one millisecond more is refused by the compiler.
set(DRIVE_CONFIG_DIR "${REPO_ROOT}/boards/stm32/OpenAMRobot/Config")
function(oamr_drive_config_probe name expect_regex)
    add_test(NAME ${name} COMMAND "${CMAKE_C_COMPILER}" -std=c11 -fsyntax-only -I "${DRIVE_CONFIG_DIR}" ${ARGN}
             "${CMAKE_CURRENT_SOURCE_DIR}/drive_config_probe.c")
    if("${expect_regex}" STREQUAL "")
        set_tests_properties(${name} PROPERTIES FAIL_REGULAR_EXPRESSION "error")
    else()
        set_tests_properties(${name} PROPERTIES PASS_REGULAR_EXPRESSION "${expect_regex}")
    endif()
endfunction()
oamr_drive_config_probe(drive_config_timeouts_default_compile "")
oamr_drive_config_probe(drive_config_timeouts_at_ceiling_compile "" -DOAMR_CMD_VEL_TIMEOUT_MS_BUILD=200 -DOAMR_HOST_HB_TIMEOUT_MS_BUILD=500)
oamr_drive_config_probe(drive_config_cmd_vel_above_200_is_refused "at most 200 ms" -DOAMR_CMD_VEL_TIMEOUT_MS_BUILD=201)
oamr_drive_config_probe(drive_config_host_hb_above_500_is_refused "at most 500 ms" -DOAMR_HOST_HB_TIMEOUT_MS_BUILD=501)
oamr_drive_config_probe(drive_config_host_hb_10s_is_refused "at most 500 ms" -DOAMR_HOST_HB_TIMEOUT_MS_BUILD=10000)
oamr_drive_config_probe(drive_config_timeout_zero_is_refused "at least 1" -DOAMR_HOST_HB_TIMEOUT_MS_BUILD=0)

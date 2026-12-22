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

# The same adapter built as the diagnostic trace images A and B (T9).
foreach(v A B)
    set(t test_teensy_board_trace_${v})
    add_executable(${t}
        ../teensy/test_teensy_board.cpp
        ${REPO_ROOT}/boards/teensy_4_0/portable_zd/teensy_zd_board.cpp)
    target_include_directories(${t} PRIVATE
        ../common ../teensy ${REPO_ROOT}/boards/teensy_4_0/portable_zd)
    target_link_libraries(${t} PRIVATE oamr_drive_all)
    target_compile_definitions(${t} PRIVATE OAMR_TEENSY_HOST_TEST=1 OAMR_TEENSY_SETUP_TRACE=1)
    if(v STREQUAL "B")
        target_compile_definitions(${t} PRIVATE OAMR_TEENSY_LATE_PIT=1)
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${t} PRIVATE -Wall -Wextra -Werror -Wshadow -Wpedantic
                               -Wno-missing-field-initializers -Wno-unused-function)
        if(OAMR_SANITIZE)
            target_compile_options(${t} PRIVATE -fsanitize=address,undefined
                                    -fno-sanitize-recover=all -fno-omit-frame-pointer)
            target_link_options(${t} PRIVATE -fsanitize=address,undefined)
        endif()
    endif()
    add_test(NAME ${t} COMMAND ${t})
endforeach()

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

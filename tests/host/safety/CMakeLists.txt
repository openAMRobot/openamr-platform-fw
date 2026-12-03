# SPDX-License-Identifier: MIT
# Lane H draft (fw3-safety-base): safety state machine, base permit, supervisor.
cmake_minimum_required(VERSION 3.16)
project(oamr_host_safety_tests LANGUAGES C)

option(OAMR_SANITIZE "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang" AND OAMR_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()
enable_testing()
set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")

add_library(oamr_safety_all STATIC
    ${REPO_ROOT}/firmware/safety/src/safety_sm.c
    ${REPO_ROOT}/firmware/safety/src/safety_sm_table.c
    ${REPO_ROOT}/firmware/safety/src/base_permit.c
    ${REPO_ROOT}/firmware/safety/src/base_safety.c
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
    ${REPO_ROOT}/firmware/canopen/src/co_sdo.c
    ${REPO_ROOT}/firmware/canopen/src/co_sdo_download.c
    ${REPO_ROOT}/firmware/canopen/src/co_nmt_emcy.c
    ${REPO_ROOT}/firmware/canopen/src/co_hb_consumer.c
    ${REPO_ROOT}/firmware/canopen/src/co_upload_sched.c
    ${REPO_ROOT}/firmware/canopen/src/config_readback.c
)
target_include_directories(oamr_safety_all PUBLIC
    ${REPO_ROOT}/firmware/safety/include
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/include
    ${REPO_ROOT}/firmware/canopen/include
)
target_link_libraries(oamr_safety_all PUBLIC m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set_source_files_properties(
        ${REPO_ROOT}/firmware/safety/src/safety_sm.c
        ${REPO_ROOT}/firmware/safety/src/safety_sm_table.c
        ${REPO_ROOT}/firmware/safety/src/base_permit.c
        ${REPO_ROOT}/firmware/safety/src/base_safety.c
        PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror;-Wconversion;-Wshadow;-Wstrict-prototypes;-Wpedantic")
endif()

add_executable(test_base_safety test_base_safety.c)
target_include_directories(test_base_safety PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_base_safety PRIVATE oamr_safety_all)
add_test(NAME test_base_safety COMMAND test_base_safety)

foreach(drv sm_vector_driver permit_vector_driver)
    add_executable(${drv} ${drv}.c)
    target_link_libraries(${drv} PRIVATE oamr_safety_all)
endforeach()

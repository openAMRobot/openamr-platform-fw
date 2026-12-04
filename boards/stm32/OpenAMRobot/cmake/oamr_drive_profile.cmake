# SPDX-License-Identifier: MIT
# Drive build profile (FW3 RC2-F02). One profile per board image.
#
#   zltech_canopen  Option A, ZLAC8015D over CANopen on FDCAN1 (default)
#   zd_pwm_encoder  Option B, ZBLD speed/direction outputs + AS5040 encoders
#                   (fw4-option-b). Outputs: no-output adapter only until the
#                   firmware owner releases the pins (App/Inc/app_zd_board.h).
#   swerve4         cycle 3 slot: interface only, never in a board image
set(OAMR_DRIVE_PROFILE "zltech_canopen" CACHE STRING "Drive build profile")
set_property(CACHE OAMR_DRIVE_PROFILE PROPERTY STRINGS zltech_canopen zd_pwm_encoder swerve4)

# Option B only. Candidate encoder pins (PB4/PB5 TIM3, PF0/PF1 TIM23) are
# not in the .ioc; they are configured only with this ON.
option(OAMR_ZD_ENCODER_PINS "Option B: configure the candidate encoder timers" OFF)
# Option B only, Debug/Renode: counters from the RAM mailbox instead of the
# timers (Renode 1.16.1 has no TIM23 and no encoder mode). Never the lab image.
option(OAMR_ZD_FAKE_COUNTERS "Option B: fake encoder counters (Renode)" OFF)

if(OAMR_DRIVE_PROFILE STREQUAL "swerve4")
    message(FATAL_ERROR
        "OAMR_DRIVE_PROFILE=swerve4: not implemented. Cycle 3 groundwork; "
        "firmware/kinematics/swerve4 is host-tested only and linked into no board image.")
elseif(NOT OAMR_DRIVE_PROFILE STREQUAL "zltech_canopen" AND
       NOT OAMR_DRIVE_PROFILE STREQUAL "zd_pwm_encoder")
    message(FATAL_ERROR "OAMR_DRIVE_PROFILE='${OAMR_DRIVE_PROFILE}' is unknown "
                        "(zltech_canopen, zd_pwm_encoder, swerve4)")
endif()
if(OAMR_ZD_FAKE_COUNTERS AND OAMR_ZD_ENCODER_PINS)
    message(FATAL_ERROR "OAMR_ZD_FAKE_COUNTERS and OAMR_ZD_ENCODER_PINS exclude each other")
endif()
if(NOT OAMR_DRIVE_PROFILE STREQUAL "zd_pwm_encoder" AND
   (OAMR_ZD_FAKE_COUNTERS OR OAMR_ZD_ENCODER_PINS))
    message(FATAL_ERROR "OAMR_ZD_* options need OAMR_DRIVE_PROFILE=zd_pwm_encoder")
endif()
message(STATUS "Drive build profile: ${OAMR_DRIVE_PROFILE}")

if(OAMR_DRIVE_PROFILE STREQUAL "zd_pwm_encoder")
    add_library(oamr_drive STATIC
        ${OAMR_FIRMWARE_ROOT}/drive_core/src/diff_drive.c
        ${OAMR_FIRMWARE_ROOT}/drive_core/src/motion_limits.c
        ${OAMR_FIRMWARE_ROOT}/drive_core/src/drive_units.c
        ${OAMR_FIRMWARE_ROOT}/drive_core/src/diff_odometry.c
        ${OAMR_FIRMWARE_ROOT}/drive_core/src/drive_control.c
        ${OAMR_FIRMWARE_ROOT}/drive/src/drive_profile.c
        ${OAMR_FIRMWARE_ROOT}/drive/zd_pwm_encoder/src/zd_pwm_encoder_backend.c
        ${OAMR_FIRMWARE_ROOT}/drive/zd_pwm_encoder/src/zd_quadrature.c
        ${OAMR_FIRMWARE_ROOT}/drive/zd_pwm_encoder/src/zd_wheel_ctrl.c
        ${OAMR_FIRMWARE_ROOT}/drive/zd_pwm_encoder/src/zd_output.c
        ${OAMR_FIRMWARE_ROOT}/drive/zd_pwm_encoder/src/zd_lab_config.c
        ${OAMR_FIRMWARE_ROOT}/drive/zd_pwm_encoder/src/zd_app.c
    )
    # zd_test_provider.c is a host-test permit provider: never in an image.
    target_include_directories(oamr_drive PUBLIC
        ${OAMR_FIRMWARE_ROOT}/common/include
        ${OAMR_FIRMWARE_ROOT}/drive_core/include
        ${OAMR_FIRMWARE_ROOT}/drive/include
        ${OAMR_FIRMWARE_ROOT}/drive/zd_pwm_encoder/include
    )
    target_compile_definitions(oamr_drive PUBLIC OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD=1)
    target_compile_options(oamr_drive PRIVATE -Wextra -Wshadow)
    target_link_libraries(oamr_drive PUBLIC m)
    set(OAMR_DRIVE_APP_SOURCES App/Src/app_drive_zd.c App/Src/app_zd_board.c)
    if(OAMR_ZD_ENCODER_PINS)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE OAMR_ZD_ENCODER_PINS=1)
        message(STATUS "Option B: candidate encoder timers TIM3/TIM23 configured")
    endif()
    if(OAMR_ZD_FAKE_COUNTERS)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE OAMR_ZD_FAKE_COUNTERS=1)
        message(STATUS "Option B: FAKE encoder counters (Renode build)")
    endif()
    message(STATUS "Option B: no-output adapter (ZBLD output pins not released)")
else()

add_library(oamr_drive STATIC
    ${OAMR_FIRMWARE_ROOT}/drive_core/src/diff_drive.c
    ${OAMR_FIRMWARE_ROOT}/drive_core/src/motion_limits.c
    ${OAMR_FIRMWARE_ROOT}/drive_core/src/drive_units.c
    ${OAMR_FIRMWARE_ROOT}/drive_core/src/diff_odometry.c
    ${OAMR_FIRMWARE_ROOT}/drive_core/src/drive_control.c
    ${OAMR_FIRMWARE_ROOT}/drive/src/drive_profile.c
    ${OAMR_FIRMWARE_ROOT}/drive/zltech_canopen/src/zlac_backend.c
    ${OAMR_FIRMWARE_ROOT}/drive/zltech_canopen/src/zlac_pinned_table.c
    ${OAMR_FIRMWARE_ROOT}/drive/zltech_canopen/src/zlac_telemetry.c
    ${OAMR_FIRMWARE_ROOT}/canopen/src/co_sdo.c
    ${OAMR_FIRMWARE_ROOT}/canopen/src/co_nmt_emcy.c
    ${OAMR_FIRMWARE_ROOT}/canopen/src/co_hb_consumer.c
    ${OAMR_FIRMWARE_ROOT}/canopen/src/co_upload_sched.c
    # Option A configuration writes with read-back (zlac_backend.c, option
    # configure_drive, off unless the application sets it).
    ${OAMR_FIRMWARE_ROOT}/canopen/src/co_sdo_download.c
)
target_include_directories(oamr_drive PUBLIC
    ${OAMR_FIRMWARE_ROOT}/common/include
    ${OAMR_FIRMWARE_ROOT}/drive_core/include
    ${OAMR_FIRMWARE_ROOT}/drive/include
    ${OAMR_FIRMWARE_ROOT}/drive/zltech_canopen/include
    ${OAMR_FIRMWARE_ROOT}/canopen/include
)
target_compile_definitions(oamr_drive PUBLIC OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN_BUILD=1)

# No-output adapter: every CAN1 frame the drive stack would send is recorded
# (app_drive_can_record()) and nothing reaches FDCAN1. For Renode runs and the
# bench "listen first" step. Off by default.
option(OAMR_DRIVE_CAN_NO_OUTPUT "Record CAN1 drive frames instead of sending them" OFF)
if(OAMR_DRIVE_CAN_NO_OUTPUT)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE OAMR_DRIVE_CAN_NO_OUTPUT=1)
endif()
target_compile_options(oamr_drive PRIVATE -Wextra -Wshadow -Wconversion)

target_link_libraries(oamr_drive PUBLIC m)
set(OAMR_DRIVE_APP_SOURCES App/Src/app_drive.c App/Src/app_drive_can.c)
endif()

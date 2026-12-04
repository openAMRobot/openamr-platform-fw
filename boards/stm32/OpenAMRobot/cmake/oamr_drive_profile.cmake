# SPDX-License-Identifier: MIT
# Drive build profile (FW3 RC2-F02). One profile per board image.
#
#   zltech_canopen  Option A, ZLAC8015D over CANopen on FDCAN1 (default)
#   zd_pwm_encoder  Option B slot: reserved, stops the board build here
#   swerve4         cycle 3 slot: interface only, never in a board image
set(OAMR_DRIVE_PROFILE "zltech_canopen" CACHE STRING "Drive build profile")
set_property(CACHE OAMR_DRIVE_PROFILE PROPERTY STRINGS zltech_canopen zd_pwm_encoder swerve4)

if(OAMR_DRIVE_PROFILE STREQUAL "zd_pwm_encoder")
    message(FATAL_ERROR
        "OAMR_DRIVE_PROFILE=zd_pwm_encoder: not implemented. Option B is on hold until its "
        "specification exists; the slot builds on the host only (tests/host/drive).")
elseif(OAMR_DRIVE_PROFILE STREQUAL "swerve4")
    message(FATAL_ERROR
        "OAMR_DRIVE_PROFILE=swerve4: not implemented. Cycle 3 groundwork; "
        "firmware/kinematics/swerve4 is host-tested only and linked into no board image.")
elseif(NOT OAMR_DRIVE_PROFILE STREQUAL "zltech_canopen")
    message(FATAL_ERROR "OAMR_DRIVE_PROFILE='${OAMR_DRIVE_PROFILE}' is unknown "
                        "(zltech_canopen, zd_pwm_encoder, swerve4)")
endif()
message(STATUS "Drive build profile: ${OAMR_DRIVE_PROFILE}")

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

# main.c calls app_drive_init() and app_drive_tick() (fw3-integrate); the
# standalone wrap of fdcan_adapter_poll() from fw3-drive-a is removed.
target_link_libraries(oamr_drive PUBLIC m)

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
)
# co_sdo_download.c is deliberately not compiled into oamr_drive. Only the
# lane H draft library oamr_safety (OAMR_SAFETY_BASE, default OFF) links it.
target_include_directories(oamr_drive PUBLIC
    ${OAMR_FIRMWARE_ROOT}/common/include
    ${OAMR_FIRMWARE_ROOT}/drive_core/include
    ${OAMR_FIRMWARE_ROOT}/drive/include
    ${OAMR_FIRMWARE_ROOT}/drive/zltech_canopen/include
    ${OAMR_FIRMWARE_ROOT}/canopen/include
)
target_compile_definitions(oamr_drive PUBLIC OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN_BUILD=1)
target_compile_options(oamr_drive PRIVATE -Wextra -Wshadow -Wconversion)

# Standalone loop hook (default OFF). On this branch main.c does not call
# app_drive_init()/app_drive_tick(): the App main loop belongs to fw3-io-a,
# which calls them through weak defaults. For Renode and bench runs of this
# branch alone, ON wraps fdcan_adapter_poll() (already called every main-loop
# pass) so the drive runs without touching main.c. Turn it OFF once the main
# loop calls app_drive_tick(), or the tick runs twice per pass.
option(OAMR_DRIVE_STANDALONE_LOOP "Run the drive from a wrap of fdcan_adapter_poll()" OFF)
target_link_libraries(oamr_drive PUBLIC m)

# Lane H draft (fw3-safety-base). Default OFF: the image is PR 1 exactly.
# OAMR_SAFETY_BASE              builds firmware/safety and App/Src/app_safety.c
#                               (state machine, inputs, drive writes; no hooks
#                               while motion is not enabled, no frame sent).
# OAMR_SAFETY_MOTION_ENABLE     registers the real permit provider.
# OAMR_SAFETY_IWDG              starts IWDG1, fed only after a complete tick.
# Two human approvals, one of them Evans; not to be flashed before approval.
option(OAMR_SAFETY_BASE "Build the lane H base safety path (draft)" OFF)
option(OAMR_SAFETY_MOTION_ENABLE "Register the real permit provider (lane H draft)" OFF)
option(OAMR_SAFETY_IWDG "Start and feed IWDG1 from the control tick (lane H draft)" OFF)
if(OAMR_SAFETY_BASE)
    if(NOT OAMR_DRIVE_PROFILE STREQUAL "zltech_canopen")
        message(FATAL_ERROR "OAMR_SAFETY_BASE needs the zltech_canopen profile")
    endif()
    add_library(oamr_safety STATIC
        ${OAMR_FIRMWARE_ROOT}/safety/src/safety_sm.c
        ${OAMR_FIRMWARE_ROOT}/safety/src/safety_sm_table.c
        ${OAMR_FIRMWARE_ROOT}/safety/src/base_safety.c
        # The safety path is the one owner of drive writes (6040h, 2000h,
        # 1017h, 2010h); the download encoder is linked only into this
        # library, never into oamr_drive (read-only guard of #47 unchanged).
        ${OAMR_FIRMWARE_ROOT}/canopen/src/co_sdo_download.c
    )
    target_include_directories(oamr_safety PUBLIC ${OAMR_FIRMWARE_ROOT}/safety/include)
    target_link_libraries(oamr_safety PUBLIC oamr_drive)
    target_compile_options(oamr_safety PRIVATE -Wextra -Wshadow -Wconversion)
    target_compile_definitions(oamr_safety PUBLIC OAMR_SAFETY_BASE_BUILD=1)
    if(OAMR_SAFETY_MOTION_ENABLE)
        target_compile_definitions(oamr_safety PUBLIC OAMR_SAFETY_MOTION_ENABLE_BUILD=1)
    endif()
    if(OAMR_SAFETY_IWDG)
        target_compile_definitions(oamr_safety PUBLIC OAMR_SAFETY_IWDG_BUILD=1)
    endif()
    message(STATUS "Lane H base safety path: ON (draft), motion_enable=${OAMR_SAFETY_MOTION_ENABLE}, iwdg=${OAMR_SAFETY_IWDG}")
endif()

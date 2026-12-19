cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME OpenAMRobot)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Clock source of the board: empty keeps the default of Config/oamr_clock_config.h
# (the 8 MHz ST-LINK MCO). X3_25MHZ builds for the 25 MHz crystal X3 (hardware
# change, docs/hardware/stm32h723/clock-source-x3.md). Applies to the HAL too,
# which reads HSE_VALUE from the same header, so it is set before any target.
set(OAMR_HSE_SOURCE "" CACHE STRING "HSE source: empty (default, STLINK_MCO_8MHZ) or X3_25MHZ")
set_property(CACHE OAMR_HSE_SOURCE PROPERTY STRINGS "" STLINK_MCO_8MHZ X3_25MHZ)
if(OAMR_HSE_SOURCE)
    if(NOT OAMR_HSE_SOURCE MATCHES "^(STLINK_MCO_8MHZ|X3_25MHZ)$")
        message(FATAL_ERROR "OAMR_HSE_SOURCE must be empty, STLINK_MCO_8MHZ or X3_25MHZ, not '${OAMR_HSE_SOURCE}'")
    endif()
    add_compile_definitions(OAMR_HSE_SOURCE=OAMR_HSE_SOURCE_${OAMR_HSE_SOURCE})
    message(STATUS "HSE source: ${OAMR_HSE_SOURCE}")
endif()

# The micro-ROS UART of the image: empty or BENCH (USART3 through the ST-LINK VCP, the default) or ROBOT (UART9 on PD14
# and PD15, wired to the reComputer UART header). Config/oamr_board_config.h, OAMR_MICROROS_UART.
set(OAMR_MICROROS_UART "" CACHE STRING "micro-ROS UART: empty (default, BENCH) or ROBOT")
set_property(CACHE OAMR_MICROROS_UART PROPERTY STRINGS "" BENCH ROBOT)
if(OAMR_MICROROS_UART)
    if(NOT OAMR_MICROROS_UART MATCHES "^(BENCH|ROBOT)$")
        message(FATAL_ERROR "OAMR_MICROROS_UART must be empty, BENCH or ROBOT, not '${OAMR_MICROROS_UART}'")
    endif()
    add_compile_definitions(OAMR_MICROROS_UART=OAMR_MICROROS_UART_${OAMR_MICROROS_UART})
    message(STATUS "micro-ROS UART: ${OAMR_MICROROS_UART}")
endif()

# Baud rate of the micro-ROS UART (Config/oamr_board_config.h, OAMR_MICROROS_UART_BAUD): 115200 for bring-up, 921600 once
# the link is stable. The generated init always holds 115200; the board code applies another rate at start.
set(OAMR_MICROROS_UART_BAUD "115200" CACHE STRING "micro-ROS UART baud rate: 115200, 230400, 460800 or 921600")
set_property(CACHE OAMR_MICROROS_UART_BAUD PROPERTY STRINGS 115200 230400 460800 921600)
if(NOT OAMR_MICROROS_UART_BAUD MATCHES "^(115200|230400|460800|921600)$")
    message(FATAL_ERROR "OAMR_MICROROS_UART_BAUD must be 115200, 230400, 460800 or 921600, not '${OAMR_MICROROS_UART_BAUD}'")
endif()
add_compile_definitions(OAMR_MICROROS_UART_BAUD_BUILD=${OAMR_MICROROS_UART_BAUD})

# Settings of the ZLAC8015D boot configuration (Config/oamr_drive_config.h): the communication power-down time 2000h (ms) and the
# two regen (brake-resistor) thresholds 2027h:03 and :04 (0.1 V). The defaults are 250 ms and the trial values 286 and 282
# (28.6 V and 28.2 V), Alex's proposal, public ID H-06b: the final threshold values are Evans's to set. The ranges are
# checked here and again by the compiler (#error) in oamr_drive_config.h; the range of 2027h is TODO(Evans) (the drive's V4.2
# object description is not public), 200 to 500 only catches a value in the wrong unit.
set(OAMR_ZLAC_COMM_LOSS_MS "250" CACHE STRING "ZLAC 2000h communication power-down time in ms (200 to 300)")
set(OAMR_ZLAC_REGEN_3_DV "286" CACHE STRING "ZLAC 2027h:03 regen threshold in 0.1 V (H-06b trial value 286, final value is Evans's)")
set(OAMR_ZLAC_REGEN_4_DV "282" CACHE STRING "ZLAC 2027h:04 regen threshold in 0.1 V (H-06b trial value 282, final value is Evans's)")
foreach(setting OAMR_ZLAC_COMM_LOSS_MS OAMR_ZLAC_REGEN_3_DV OAMR_ZLAC_REGEN_4_DV)
    if(NOT ${${setting}} MATCHES "^[0-9]+$")
        message(FATAL_ERROR "${setting} must be a whole number, not '${${setting}}'")
    endif()
endforeach()
if(OAMR_ZLAC_COMM_LOSS_MS LESS 200 OR OAMR_ZLAC_COMM_LOSS_MS GREATER 300)
    message(FATAL_ERROR "OAMR_ZLAC_COMM_LOSS_MS must be 200 to 300 (ms), not ${OAMR_ZLAC_COMM_LOSS_MS}")
endif()
foreach(setting OAMR_ZLAC_REGEN_3_DV OAMR_ZLAC_REGEN_4_DV)
    if(${${setting}} LESS 200 OR ${${setting}} GREATER 500)
        message(FATAL_ERROR "${setting} must be 200 to 500 (0.1 V; the range is TODO(Evans)), not '${${setting}}'")
    endif()
endforeach()
add_compile_definitions(OAMR_ZLAC_COMM_LOSS_MS_BUILD=${OAMR_ZLAC_COMM_LOSS_MS}
                        OAMR_ZLAC_REGEN_3_DV_BUILD=${OAMR_ZLAC_REGEN_3_DV}
                        OAMR_ZLAC_REGEN_4_DV_BUILD=${OAMR_ZLAC_REGEN_4_DV})

# Optional whole-number settings of Config/oamr_drive_config.h: empty = the default of the header (or "unset" where the header has no
# default), otherwise the value is passed to the compiler as NAME_BUILD and range-checked there (#error).
function(oamr_optional_setting name doc)
    set(${name} "" CACHE STRING "${doc}")
    if(NOT "${${name}}" STREQUAL "")
        if(NOT "${${name}}" MATCHES "^-?[0-9]+$")
            message(FATAL_ERROR "${name} must be a whole number, not '${${name}}'")
        endif()
        add_compile_definitions(${name}_BUILD=${${name}})
    endif()
endfunction()
oamr_optional_setting(OAMR_WHEEL_LEFT_SIGN "Mounting sign of the left wheel, 1 or -1 (bench, TODO(Evans))")
oamr_optional_setting(OAMR_WHEEL_RIGHT_SIGN "Mounting sign of the right wheel, 1 or -1 (bench, TODO(Evans))")
oamr_optional_setting(OAMR_ENCODER_COUNTS_PER_REV "Counts of 6064h per wheel revolution (no default: measured wheels up, TODO(Evans))")
# Step 2.2 part B: the motion settings (Config/oamr_drive_config.h has the units, the defaults and the ranges).
oamr_optional_setting(OAMR_WHEEL_RADIUS_UM "Wheel radius in micrometres (no default, measured, TODO(Evans))")
oamr_optional_setting(OAMR_TRACK_UM "Distance between the wheels in micrometres (no default, measured, TODO(Evans))")
oamr_optional_setting(OAMR_MAX_LINEAR_MMPS "Speed ceiling in mm/s (default 300; 500 is the ceiling of the drive core)")
oamr_optional_setting(OAMR_LINEAR_DECEL_MMPS2 "Deceleration limit in mm/s2 (default 1500)")
oamr_optional_setting(OAMR_LINEAR_ACCEL_MMPS2 "Acceleration limit in mm/s2 (no default, TODO(Evans))")
oamr_optional_setting(OAMR_MAX_ANGULAR_MRPS "Angular speed limit in mrad/s (no default, TODO(Evans))")
oamr_optional_setting(OAMR_ANGULAR_ACCEL_MRPS2 "Angular acceleration limit in mrad/s2 (no default, TODO(Evans))")
oamr_optional_setting(OAMR_ANGULAR_DECEL_MRPS2 "Angular deceleration limit in mrad/s2 (no default, TODO(Evans))")
oamr_optional_setting(OAMR_CMD_VEL_TIMEOUT_MS "The command is stale after this many ms (default 200)")
oamr_optional_setting(OAMR_HOST_HB_TIMEOUT_MS "The host heartbeat is lost after this many ms (default 500)")
oamr_optional_setting(OAMR_CONTROL_PERIOD_MS "Period of the drive-control tick in ms (default 20)")
oamr_optional_setting(OAMR_ENABLE_STEP_TIMEOUT_MS "Time the drive has per step of the enable sequence, ms (default 200, TODO(Evans))")
oamr_optional_setting(OAMR_RAMP_MAX_MS "Longest controlled stop before the drive is disabled, ms (default 500, TODO(Evans))")
oamr_optional_setting(OAMR_DISABLE_RETRY_MS "The disable controlword is repeated after this many ms (default 100, TODO(Evans))")
oamr_optional_setting(OAMR_RELEASE_IMAGE "1 for a tagged release image (set by the release workflow): the build then refuses the H-06b trial regen thresholds unless acknowledged (default 0)")
oamr_optional_setting(OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED "1: this release image is a trial image with the regen thresholds 286/282, for a robot whose 24 V arms are DISCONNECTED (default 0)")
oamr_optional_setting(OAMR_ZLAC_RULINGS_APPROVED "1 only after the owner has ruled on 2026h:03, 2030h:02, 2030h:07 and 2030h:08 (default 0: the enable is refused)")
# Step 2.4: base_stopped (provisional), see Config/oamr_base_config.h.
oamr_optional_setting(OAMR_BASE_STOPPED_RPM_X100 "base_stopped: both wheels below this speed, hundredths of a r/min (default 100)")
oamr_optional_setting(OAMR_BASE_STOPPED_HOLD_MS "base_stopped: for this long, ms (default 500)")
# The micro-ROS client is built only when libmicroros is given (tools/uros/build_libmicroros.sh makes it: libmicroros.a and include/).
set(OAMR_MICROROS_LIB_DIR "" CACHE PATH "Directory of libmicroros (libmicroros.a and include/); empty = an image without the micro-ROS client")
# The firmware version of BaseStatus: the commit of the tree.
execute_process(COMMAND git -C "${CMAKE_CURRENT_SOURCE_DIR}" rev-parse --short=12 HEAD OUTPUT_VARIABLE OAMR_GIT_SHA OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE OAMR_GIT_RESULT)
if(NOT OAMR_GIT_RESULT EQUAL 0 OR "${OAMR_GIT_SHA}" STREQUAL "")
    set(OAMR_GIT_SHA "unknown")
endif()
add_compile_definitions(OAMR_FIRMWARE_VERSION_BUILD="${OAMR_GIT_SHA}")
oamr_optional_setting(OAMR_BRINGUP_TEST_VALUES "1: settings without a recorded value take TEST values (bench and Renode only; default 0)")

# Settings of the Daly BMS on FDCAN2 and of FW-6 (Config/oamr_bms_config.h, step 2.3): empty = the default of the header, otherwise the value is
# passed to the compiler as NAME_BUILD and range-checked there (#error) as well. The FW-6 threshold is 22400 mV (22.4 V) or higher.
oamr_optional_setting(OAMR_BMS_BOARD_NUMBER "Board number of the Daly BMS, 1 to 127 (default 1)")
oamr_optional_setting(OAMR_BMS_POLL_PERIOD_MS "Period of the BMS query in ms, 100 to 10000 (default 1000; the sheet shows 2000)")
oamr_optional_setting(OAMR_BMS_STALE_PERIODS "Poll periods without a sign of life before the BMS is stale, 1 to 10 (default 3)")
oamr_optional_setting(OAMR_FW6_LOW_BATTERY_MV "FW-6 low-battery threshold in mV, 22400 or higher (default 22400)")
oamr_optional_setting(OAMR_FW6_HYSTERESIS_MV "FW-6 recovery band in mV above the threshold, 0 to 5000 (default 500)")
oamr_optional_setting(OAMR_BMS_REQUIRE_LIFE_PROGRESS "1: a Life counter that does not roll is no sign of life (default 0: rule off until checked on the real Daly)")
if(NOT "${OAMR_FW6_LOW_BATTERY_MV}" STREQUAL "" AND OAMR_FW6_LOW_BATTERY_MV LESS 22400)
    message(FATAL_ERROR "OAMR_FW6_LOW_BATTERY_MV must be 22400 (22.4 V) or higher, not ${OAMR_FW6_LOW_BATTERY_MV}")
endif()

# The lift permit, the CTL-017 link on FDCAN3 and the base motion interlock (lane H, Phase 3): the named settings of Config/oamr_lift_config.h. Empty =
# the default of the header; a value is passed to the compiler as NAME_BUILD and range-checked there (#error). Defaults and reasons are in the header
# and in docs/safety/h723-lift-permit.md.
oamr_optional_setting(OAMR_LIFT_PERMIT_PERIOD_MS "Period of the permit frame 0x410 in ms (default 50)")
oamr_optional_setting(OAMR_LIFT_PERMIT_STALE_MS "CTL-017's stale time of the permit in ms, recorded only (default 200)")
oamr_optional_setting(OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS "CTL-017 heartbeat lost after this many ms (default 300, D15)")
oamr_optional_setting(OAMR_LIFT_HB_PRODUCER_MS "Period of the base controller heartbeat 0x701 in ms (default 100, TODO(Evans))")
oamr_optional_setting(OAMR_LIFT_STATUS_TIMEOUT_MS "TPDO1 LiftStatus lost after this many ms (default 300, TODO(Evans))")
oamr_optional_setting(OAMR_LIFT_NMT_RETRY_MS "NMT start repeated this often in ms (default 100, TODO(Evans))")
oamr_optional_setting(OAMR_LIFT_UNKNOWN_HOLD_MS "A denied permit is reported UNKNOWN for this many ms after boot (default 1000, TODO(Evans))")
# base_stopped has ONE rule and one setting (OAMR_BASE_STOPPED_RPM_X100, OAMR_BASE_STOPPED_HOLD_MS above); the permit takes its result. The three lift settings
# that used to be here are gone, and a configuration that still passes one is refused rather than ignored.
foreach(_oamr_removed OAMR_LIFT_STOP_HOLD_MS OAMR_LIFT_STOP_WHEEL_MRPM OAMR_LIFT_WHEEL_STALE_MS)
    if(DEFINED ${_oamr_removed} AND NOT "${${_oamr_removed}}" STREQUAL "")
        message(FATAL_ERROR "${_oamr_removed} no longer exists: base_stopped has one rule, set OAMR_BASE_STOPPED_RPM_X100 and OAMR_BASE_STOPPED_HOLD_MS")
    endif()
endforeach()
oamr_optional_setting(OAMR_LIFT_ARM_STALE_MS "ArmStatus older than this many ms is stale (default 200, TODO(Evans))")

# Profiles. OAMR_DEPLOY_PROFILE: the deploy / release profile; the four Release presets set it ON, and a plain Release build defaults to ON.
# OAMR_BENCH_NO_ARMS: the bench profile "no arms fitted" (Stage 1, arms unplugged): the motion interlock skips its ArmStatus check, nothing else.
# The two together are refused here, and again by the compiler (Config/oamr_lift_config.h).
if(CMAKE_BUILD_TYPE STREQUAL "Release")
    set(_oamr_deploy_default ON)
else()
    set(_oamr_deploy_default OFF)
endif()
option(OAMR_DEPLOY_PROFILE "Deploy / release profile: refuses the bench profile" ${_oamr_deploy_default})
option(OAMR_BENCH_NO_ARMS "Bench profile 'no arms fitted': the motion interlock skips its ArmStatus check (never in a deploy build)" OFF)
if(OAMR_DEPLOY_PROFILE AND OAMR_BENCH_NO_ARMS)
    message(FATAL_ERROR "OAMR_BENCH_NO_ARMS (bench profile 'no arms fitted') is refused in the deploy / release profile (OAMR_DEPLOY_PROFILE): "
                        "it skips the ArmStatus check of the motion interlock. Use the Bench-NoArms preset for a bench image.")
endif()
if(OAMR_DEPLOY_PROFILE)
    add_compile_definitions(OAMR_DEPLOY_PROFILE_BUILD=1)
endif()
if(OAMR_BENCH_NO_ARMS)
    add_compile_definitions(OAMR_BENCH_NO_ARMS_BUILD=1)
    message(STATUS "BENCH PROFILE: no arms fitted (the motion interlock skips the ArmStatus check; the lift permit is not changed)")
endif()

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723xG_flash.ld"
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Board port and the portable modules it uses (no HAL in firmware/)
set(OAMR_REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../..)

# The vendor system_stm32h7xx.c is built in the STM32_Drivers object library. Its ExitRun0Mode()
# (called from Reset_Handler before .data and .bss are initialised) uses the bounded early wait
# and the early-boot numbers, so it needs these two include directories.
target_include_directories(STM32_Drivers PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Config
    ${OAMR_REPO_ROOT}/firmware/safety_io/include
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    App/Src/board_base_status.c
    App/Src/board_boot.c
    App/Src/board_bms.c
    App/Src/board_can.c
    App/Src/board_can3.c
    App/Src/board_can2.c
    App/Src/board_clock.c
    App/Src/board_fdcan_rx.c
    App/Src/board_debug.c
    App/Src/board_drive.c
    App/Src/board_drive_cfg.c
    App/Src/board_host_if.c
    App/Src/board_io.c
    App/Src/board_lift.c
    App/Src/board_loop.c
    App/Src/board_motion.c
    App/Src/board_sense.c
    App/Src/board_transport.c
    App/Src/board_uros.c
    App/Src/board_stdio.c
    App/Src/board_watchdog.c
    App/Src/stm32h7_reset_flags.c
    ${OAMR_REPO_ROOT}/firmware/timebase/src/tick_clock.c
    ${OAMR_REPO_ROOT}/firmware/battery_monitor/src/adc_divider.c
    ${OAMR_REPO_ROOT}/firmware/battery_monitor/src/adc_average.c
    ${OAMR_REPO_ROOT}/firmware/battery_monitor/src/battery_fw6.c
    ${OAMR_REPO_ROOT}/firmware/bms_daly/src/bms_daly.c
    ${OAMR_REPO_ROOT}/firmware/safety_io/src/output_safe_state.c
    ${OAMR_REPO_ROOT}/firmware/safety_io/src/reset_cause.c
    ${OAMR_REPO_ROOT}/firmware/safety_io/src/debounce.c
    ${OAMR_REPO_ROOT}/firmware/safety_io/src/loop_gate.c
    ${OAMR_REPO_ROOT}/firmware/transport/src/byte_ring.c
    ${OAMR_REPO_ROOT}/firmware/transport/src/can_tx_tracker.c
    ${OAMR_REPO_ROOT}/firmware/transport/src/fdcan_rx.c
    ${OAMR_REPO_ROOT}/firmware/transport/src/stage_seq.c
    ${OAMR_REPO_ROOT}/firmware/transport/src/uart_rx.c
    # The ZLAC8015D drive path of #95: the CANopen client pieces, the ZLAC backend with its pinned table, the units
    ${OAMR_REPO_ROOT}/firmware/canopen/src/co_cobid.c
    ${OAMR_REPO_ROOT}/firmware/canopen/src/co_hb_consumer.c
    ${OAMR_REPO_ROOT}/firmware/canopen/src/co_nmt_emcy.c
    ${OAMR_REPO_ROOT}/firmware/canopen/src/co_sdo.c
    ${OAMR_REPO_ROOT}/firmware/canopen/src/co_sdo_download.c
    ${OAMR_REPO_ROOT}/firmware/canopen/src/co_upload_sched.c
    ${OAMR_REPO_ROOT}/firmware/canopen/src/config_readback.c
    ${OAMR_REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_backend.c
    ${OAMR_REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_pinned_table.c
    ${OAMR_REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_telemetry.c
    ${OAMR_REPO_ROOT}/firmware/drive_core/src/drive_units.c
    # Step 2.2 part B: the drive control of #95 (limits, wheel targets, odometry) and the motion supervisor with the host interface
    ${OAMR_REPO_ROOT}/firmware/drive_core/src/diff_drive.c
    ${OAMR_REPO_ROOT}/firmware/drive_core/src/diff_odometry.c
    ${OAMR_REPO_ROOT}/firmware/drive_core/src/motion_limits.c
    ${OAMR_REPO_ROOT}/firmware/drive_core/src/drive_control.c
    ${OAMR_REPO_ROOT}/firmware/motion_safety/src/host_if.c
    ${OAMR_REPO_ROOT}/firmware/motion_safety/src/motion_supervisor.c
    # The lift permit producer, the motion interlock and the CTL-017 link (lane H, Phase 3)
    ${OAMR_REPO_ROOT}/firmware/safety/src/base_permit.c
    ${OAMR_REPO_ROOT}/firmware/safety/src/motion_interlock.c
    ${OAMR_REPO_ROOT}/firmware/lift_link/src/lift_link.c
    ${OAMR_REPO_ROOT}/firmware/lift_link/src/lift_tx.c
    ${OAMR_REPO_ROOT}/firmware/lift_link/src/lift_blocking.c
    ${OAMR_REPO_ROOT}/firmware/lift_link/src/lift_permit.c
    # Step 2.4: the content of the two status topics
    ${OAMR_REPO_ROOT}/firmware/base_status/src/base_status.c
)

# The board files are not matched by the CI warning filter for Core/ and
# firmware/ paths, so build them with warnings as errors here.
set_source_files_properties(
    App/Src/board_boot.c App/Src/board_bms.c App/Src/board_can.c App/Src/board_can2.c App/Src/board_can3.c App/Src/board_fdcan_rx.c App/Src/board_clock.c App/Src/board_debug.c App/Src/board_drive.c
    App/Src/board_base_status.c App/Src/board_drive_cfg.c App/Src/board_host_if.c App/Src/board_io.c App/Src/board_lift.c App/Src/board_loop.c App/Src/board_motion.c
    App/Src/board_sense.c App/Src/board_stdio.c App/Src/board_transport.c App/Src/board_watchdog.c App/Src/stm32h7_reset_flags.c
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    App/Inc
    Config
    ${OAMR_REPO_ROOT}/firmware/common/include
    ${OAMR_REPO_ROOT}/firmware/timebase/include
    ${OAMR_REPO_ROOT}/firmware/battery_monitor/include
    ${OAMR_REPO_ROOT}/firmware/bms_daly/include
    ${OAMR_REPO_ROOT}/firmware/safety_io/include
    ${OAMR_REPO_ROOT}/firmware/transport/include
    ${OAMR_REPO_ROOT}/firmware/canopen/include
    ${OAMR_REPO_ROOT}/firmware/drive/include
    ${OAMR_REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${OAMR_REPO_ROOT}/firmware/drive_core/include
    ${OAMR_REPO_ROOT}/firmware/motion_safety/include
    ${OAMR_REPO_ROOT}/firmware/safety/include
    ${OAMR_REPO_ROOT}/firmware/lift_link/include
    ${OAMR_REPO_ROOT}/firmware/base_status/include
)

# The micro-ROS client (step 2.4): libmicroros from tools/uros/build_libmicroros.sh. The ROS headers are third-party code: board_uros.c is built with warnings on, not as errors.
if(NOT "${OAMR_MICROROS_LIB_DIR}" STREQUAL "")
    if(NOT EXISTS "${OAMR_MICROROS_LIB_DIR}/libmicroros.a")
        message(FATAL_ERROR "OAMR_MICROROS_LIB_DIR has no libmicroros.a: ${OAMR_MICROROS_LIB_DIR}")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE OAMR_MICROROS_ENABLED=1)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${OAMR_MICROROS_LIB_DIR}/include)
    target_link_libraries(${CMAKE_PROJECT_NAME} ${OAMR_MICROROS_LIB_DIR}/libmicroros.a m)
endif()

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

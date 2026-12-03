# SPDX-License-Identifier: MIT
# Host SIL node for the Option A drive: the real core and backend on vcan.
cmake_minimum_required(VERSION 3.16)
project(oamr_drive_sil LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
add_executable(drive_sil_node
    drive_sil_node.c
    ${REPO_ROOT}/firmware/drive_core/src/diff_drive.c
    ${REPO_ROOT}/firmware/drive_core/src/motion_limits.c
    ${REPO_ROOT}/firmware/drive_core/src/drive_units.c
    ${REPO_ROOT}/firmware/drive_core/src/diff_odometry.c
    ${REPO_ROOT}/firmware/drive_core/src/drive_control.c
    ${REPO_ROOT}/firmware/drive/src/drive_profile.c
    ${REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_backend.c
    ${REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_pinned_table.c
    ${REPO_ROOT}/firmware/drive/zltech_canopen/src/zlac_telemetry.c
    ${REPO_ROOT}/firmware/canopen/src/co_sdo.c
    ${REPO_ROOT}/firmware/canopen/src/co_nmt_emcy.c
    ${REPO_ROOT}/firmware/canopen/src/co_hb_consumer.c
    ${REPO_ROOT}/firmware/canopen/src/co_upload_sched.c)
target_include_directories(drive_sil_node PRIVATE
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${REPO_ROOT}/firmware/canopen/include)
target_compile_options(drive_sil_node PRIVATE -Wall -Wextra -Werror)
target_link_libraries(drive_sil_node PRIVATE m)

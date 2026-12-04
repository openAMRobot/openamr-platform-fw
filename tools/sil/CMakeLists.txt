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
    ${REPO_ROOT}/firmware/canopen/src/co_upload_sched.c
    ${REPO_ROOT}/firmware/canopen/src/co_sdo_download.c)
target_include_directories(drive_sil_node PRIVATE
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/drive/zltech_canopen/include
    ${REPO_ROOT}/firmware/canopen/include)
target_compile_options(drive_sil_node PRIVATE -Wall -Wextra -Werror)
target_link_libraries(drive_sil_node PRIVATE m)

# Base I/O SIL node with micro-ROS (optional: needs a host libmicroros built
# by tools/uros/build_libmicroros.sh OUT_DIR host).
set(OAMR_UROS_HOST_DIR "" CACHE PATH "Output directory of build_libmicroros.sh ... host")
if(OAMR_UROS_HOST_DIR)
    get_target_property(_drive_src drive_sil_node SOURCES)
    list(REMOVE_ITEM _drive_src drive_sil_node.c)
    get_target_property(_drive_inc drive_sil_node INCLUDE_DIRECTORIES)
    add_executable(base_uros_sil_node
        base_uros_sil_node.c
        ${_drive_src}
        ${REPO_ROOT}/firmware/uros/src/uros_app.c
        ${REPO_ROOT}/firmware/uros/src/uros_sm.c
        ${REPO_ROOT}/firmware/uros/src/uros_alloc.c
        ${REPO_ROOT}/firmware/base_status/src/base_status.c
        ${REPO_ROOT}/firmware/lift_link/src/lift_link.c
    )
    target_include_directories(base_uros_sil_node PRIVATE
        ${_drive_inc}
        ${REPO_ROOT}/firmware/uros/include
        ${REPO_ROOT}/firmware/base_status/include
        ${REPO_ROOT}/firmware/lift_link/include
        ${REPO_ROOT}/firmware/diagnostics/include
        ${OAMR_UROS_HOST_DIR}/include
    )
    file(GLOB _uros_inc LIST_DIRECTORIES true "${OAMR_UROS_HOST_DIR}/include/*")
    target_include_directories(base_uros_sil_node SYSTEM PRIVATE ${_uros_inc})
    target_link_libraries(base_uros_sil_node PRIVATE
        ${OAMR_UROS_HOST_DIR}/libmicroros.a m)
endif()

# Option B SIL node with micro-ROS (needs a host libmicroros built with
# OAMR_UROS_META=colcon-zd.meta tools/uros/build_libmicroros.sh OUT_DIR host).
set(OAMR_UROS_ZD_HOST_DIR "" CACHE PATH "Host libmicroros of colcon-zd.meta")
if(OAMR_UROS_ZD_HOST_DIR)
    add_executable(zd_uros_sil_node
        zd_uros_sil_node.c
        ${REPO_ROOT}/firmware/drive_core/src/diff_drive.c
        ${REPO_ROOT}/firmware/drive_core/src/motion_limits.c
        ${REPO_ROOT}/firmware/drive_core/src/drive_units.c
        ${REPO_ROOT}/firmware/drive_core/src/diff_odometry.c
        ${REPO_ROOT}/firmware/drive_core/src/drive_control.c
        ${REPO_ROOT}/firmware/drive/src/drive_profile.c
        ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_pwm_encoder_backend.c
        ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_quadrature.c
        ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_wheel_ctrl.c
        ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_output.c
        ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_lab_config.c
        ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_app.c
        ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/src/zd_test_provider.c
        ${REPO_ROOT}/firmware/uros/src/uros_app.c
        ${REPO_ROOT}/firmware/uros/src/uros_sm.c
        ${REPO_ROOT}/firmware/uros/src/uros_alloc.c
    )
    target_compile_definitions(zd_uros_sil_node PRIVATE OAMR_UROS_ZD=1)
    target_include_directories(zd_uros_sil_node PRIVATE
        ${REPO_ROOT}/firmware/common/include
        ${REPO_ROOT}/firmware/drive_core/include
        ${REPO_ROOT}/firmware/drive/include
        ${REPO_ROOT}/firmware/drive/zd_pwm_encoder/include
        ${REPO_ROOT}/firmware/uros/include
        ${REPO_ROOT}/firmware/base_status/include
        ${REPO_ROOT}/firmware/lift_link/include
        ${REPO_ROOT}/firmware/diagnostics/include
        ${OAMR_UROS_ZD_HOST_DIR}/include
    )
    file(GLOB _uros_zd_inc LIST_DIRECTORIES true "${OAMR_UROS_ZD_HOST_DIR}/include/*")
    target_include_directories(zd_uros_sil_node SYSTEM PRIVATE ${_uros_zd_inc})
    target_compile_options(zd_uros_sil_node PRIVATE -Wall -Wextra)
    target_link_libraries(zd_uros_sil_node PRIVATE ${OAMR_UROS_ZD_HOST_DIR}/libmicroros.a m)
endif()

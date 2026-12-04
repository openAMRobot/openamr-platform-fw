# SPDX-License-Identifier: MIT
# Base I/O (lane A2, RC2-F08/F09): CTL-017 lift link, I8 base status, and
# optionally the micro-ROS node on USART3.
#
# OAMR_BASE_UROS (default OFF): link libmicroros and run the micro-ROS node
# on USART3. USART3 is then micro-ROS only and the diagnostics text stream
# (Evans #78) is silent. Needs OAMR_UROS_DIR = output of
# tools/uros/build_libmicroros.sh. OFF keeps Evans's USART3 diagnostics.
add_library(oamr_base_io STATIC
    ${OAMR_FIRMWARE_ROOT}/lift_link/src/lift_link.c
    ${OAMR_FIRMWARE_ROOT}/lift_link/src/lift_aux.c
    ${OAMR_FIRMWARE_ROOT}/base_status/src/base_status.c
)
target_include_directories(oamr_base_io PUBLIC
    ${OAMR_FIRMWARE_ROOT}/lift_link/include
    ${OAMR_FIRMWARE_ROOT}/base_status/include
    ${OAMR_FIRMWARE_ROOT}/common/include
    ${OAMR_FIRMWARE_ROOT}/diagnostics/include
)
target_link_libraries(oamr_base_io PUBLIC oamr_drive)
target_compile_options(oamr_base_io PRIVATE -Wextra -Wshadow -Wconversion)
target_link_libraries(${CMAKE_PROJECT_NAME} oamr_base_io)

execute_process(COMMAND git describe --always --dirty --abbrev=12
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                OUTPUT_VARIABLE OAMR_GIT_DESCRIBE OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)
if(NOT OAMR_GIT_DESCRIBE)
    set(OAMR_GIT_DESCRIBE "unknown")
endif()

set(OAMR_USART3_LAB_BAUD "115200" CACHE STRING "USART3 ST-LINK VCP baud rate")
if(NOT OAMR_USART3_LAB_BAUD MATCHES "^[1-9][0-9]+$")
    message(FATAL_ERROR "OAMR_USART3_LAB_BAUD must be a positive decimal baud rate")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    OAMR_USART3_LAB_BAUD=${OAMR_USART3_LAB_BAUD})

option(OAMR_BASE_UROS "micro-ROS node on USART3 (replaces the diagnostics stream)" OFF)
set(OAMR_UROS_DIR "" CACHE PATH "Output directory of tools/uros/build_libmicroros.sh")
if(OAMR_BASE_UROS)
    if(NOT EXISTS "${OAMR_UROS_DIR}/libmicroros.a")
        message(FATAL_ERROR "OAMR_BASE_UROS=ON needs OAMR_UROS_DIR with libmicroros.a "
                            "(tools/uros/build_libmicroros.sh OUT_DIR)")
    endif()
    add_library(oamr_uros STATIC
        ${OAMR_FIRMWARE_ROOT}/uros/src/uros_app.c
        ${OAMR_FIRMWARE_ROOT}/uros/src/uros_sm.c
        ${OAMR_FIRMWARE_ROOT}/uros/src/uros_alloc.c
    )
    # In the executable, not the archive: the heap wraps and rand() must be
    # defined before newlib is scanned.
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/Src/uros_platform.c)
    file(GLOB _uros_inc LIST_DIRECTORIES true "${OAMR_UROS_DIR}/include/*")
    target_compile_definitions(oamr_uros PRIVATE OAMR_UROS_LAB_SERIAL_BUDGET=1)
    target_include_directories(oamr_uros PUBLIC ${OAMR_FIRMWARE_ROOT}/uros/include)
    target_include_directories(oamr_uros SYSTEM PUBLIC ${OAMR_UROS_DIR}/include ${_uros_inc})
    target_link_libraries(oamr_uros PUBLIC oamr_base_io ${OAMR_UROS_DIR}/libmicroros.a)
    target_link_libraries(${CMAKE_PROJECT_NAME} oamr_uros)
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
        -Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc,--wrap=free
        -Wl,--wrap=_malloc_r,--wrap=_calloc_r,--wrap=_realloc_r,--wrap=_free_r)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE OAMR_BASE_UROS=1
        OAMR_FIRMWARE_VERSION="${OAMR_GIT_DESCRIBE}")
    if(OAMR_DRIVE_PROFILE STREQUAL "zd_pwm_encoder")
        # Option B topic set: needs the libmicroros of colcon-zd.meta
        # (14 publishers, 3 subscriptions).
        if(NOT EXISTS "${OAMR_UROS_DIR}/pins.stamp")
            message(FATAL_ERROR "OAMR_UROS_DIR has no pins.stamp")
        endif()
        target_compile_definitions(oamr_uros PUBLIC OAMR_UROS_ZD=1)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE OAMR_UROS_ZD=1)
    endif()
    message(STATUS "Base I/O: micro-ROS on USART3 (${OAMR_UROS_DIR})")
else()
    message(STATUS "Base I/O: lift link and status only; USART3 diagnostics stream")
endif()

# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_drive_core_tests LANGUAGES C)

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

add_library(oamr_drive_core STATIC
    ${REPO_ROOT}/firmware/drive_core/src/diff_drive.c
    ${REPO_ROOT}/firmware/drive_core/src/motion_limits.c
    ${REPO_ROOT}/firmware/drive_core/src/drive_units.c
    ${REPO_ROOT}/firmware/drive_core/src/diff_odometry.c
    ${REPO_ROOT}/firmware/drive_core/src/drive_control.c
    ${REPO_ROOT}/firmware/drive/src/drive_profile.c
)
target_include_directories(oamr_drive_core PUBLIC
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/drive/include
)
target_link_libraries(oamr_drive_core PUBLIC m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_drive_core PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()

function(oamr_add_host_test target)
    add_executable(${target} ${ARGN})
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_link_libraries(${target} PRIVATE oamr_drive_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow
                               -Wstrict-prototypes -Wpedantic -Wno-float-equal)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

oamr_add_host_test(test_kinematics_limits test_kinematics_limits.c)
oamr_add_host_test(test_odometry test_odometry.c)
# The fake backend lives only in this test: it proves a second backend
# (Option B later) fits the core with no core change.
oamr_add_host_test(test_drive_control test_drive_control.c)

# The core must never include a concrete backend header (FW3 rule 7.5).
add_test(NAME drive_core_include_guard
    COMMAND ${CMAKE_COMMAND} -DREPO_ROOT=${REPO_ROOT}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/include_guard.cmake)

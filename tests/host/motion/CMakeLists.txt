# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_motion_tests LANGUAGES C)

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

# The portable motion supervisor and the host interface observer: no HAL, no CAN driver, no clock of their own.
add_library(oamr_motion STATIC
    ${REPO_ROOT}/firmware/motion_safety/src/host_if.c
    ${REPO_ROOT}/firmware/motion_safety/src/motion_supervisor.c
)
target_include_directories(oamr_motion PUBLIC
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/motion_safety/include
)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_motion PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()

function(oamr_add_motion_test target)
    add_executable(${target} ${target}.c)
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_link_libraries(${target} PRIVATE oamr_motion)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -Wshadow
                               -Wstrict-prototypes -Wpedantic)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

oamr_add_motion_test(test_host_if)
oamr_add_motion_test(test_motion_supervisor)

# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_base_status_tests LANGUAGES C)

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

# The content of /base/status and /base/aux_status: portable C, no ROS type, no HAL.
add_library(oamr_base_status STATIC
    ${REPO_ROOT}/firmware/base_status/src/base_status.c
    ${REPO_ROOT}/firmware/motion_safety/src/motion_supervisor.c
)
target_include_directories(oamr_base_status PUBLIC
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/motion_safety/include
    ${REPO_ROOT}/firmware/base_status/include
)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_base_status PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()
target_link_libraries(oamr_base_status PUBLIC m)

function(oamr_add_base_status_test target)
    add_executable(${target} ${target}.c)
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_link_libraries(${target} PRIVATE oamr_base_status)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -Wshadow
                               -Wstrict-prototypes -Wpedantic)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

oamr_add_base_status_test(test_base_status)

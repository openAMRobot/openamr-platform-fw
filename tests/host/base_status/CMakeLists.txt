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
set(OAMR_STRICT -Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic)

add_library(oamr_base_status STATIC
    ${REPO_ROOT}/firmware/base_status/src/base_status.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_link.c
)
target_include_directories(oamr_base_status PUBLIC
    ${REPO_ROOT}/firmware/base_status/include
    ${REPO_ROOT}/firmware/lift_link/include
    ${REPO_ROOT}/firmware/drive_core/include
    ${REPO_ROOT}/firmware/drive/include
    ${REPO_ROOT}/firmware/diagnostics/include
    ${REPO_ROOT}/firmware/common/include
)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_base_status PRIVATE ${OAMR_STRICT})
endif()

add_executable(test_base_status test_base_status.c)
target_include_directories(test_base_status PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_base_status PRIVATE oamr_base_status)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_base_status PRIVATE ${OAMR_STRICT} -Wno-float-equal)
endif()
add_test(NAME test_base_status COMMAND test_base_status)

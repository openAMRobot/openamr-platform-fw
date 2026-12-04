# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_transport_tests LANGUAGES C)

option(OAMR_SANITIZE "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ON)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    if(OAMR_SANITIZE)
        if(WIN32)
            message(FATAL_ERROR
                "OAMR_SANITIZE=ON is not supported by this project on Windows. "
                "Configure with -DOAMR_SANITIZE=OFF.")
        endif()
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

enable_testing()

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")

add_executable(test_can_tx_queue
    test_can_tx_queue.c
    ${REPO_ROOT}/firmware/transport/src/can_tx_queue.c
    ${REPO_ROOT}/firmware/common/src/bounded_queue.c)
target_include_directories(test_can_tx_queue PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/transport/include)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_can_tx_queue PRIVATE -Wall -Wextra -Werror -Wconversion
                           -Wshadow -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_can_tx_queue COMMAND test_can_tx_queue)

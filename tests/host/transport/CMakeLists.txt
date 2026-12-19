# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_transport_tests LANGUAGES C)

option(OAMR_SANITIZE "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ON)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

find_package(Threads REQUIRED)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    if(OAMR_SANITIZE)
        add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all
                            -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

enable_testing()

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")

# Portable byte transport pieces: pure C11, no HAL, no register access.
add_library(oamr_transport STATIC
    ${REPO_ROOT}/firmware/transport/src/byte_ring.c
    ${REPO_ROOT}/firmware/transport/src/fdcan_rx.c
    ${REPO_ROOT}/firmware/transport/src/can_tx_tracker.c
    ${REPO_ROOT}/firmware/transport/src/uart_rx.c
    ${REPO_ROOT}/firmware/transport/src/stage_seq.c
)
target_include_directories(oamr_transport PUBLIC ${REPO_ROOT}/firmware/transport/include)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_transport PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow
                           -Wstrict-prototypes -Wpedantic)
endif()

function(oamr_add_transport_test target)
    add_executable(${target} ${target}.c)
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../../../boards/stm32/OpenAMRobot/Config")
    target_link_libraries(${target} PRIVATE oamr_transport Threads::Threads)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow
                               -Wstrict-prototypes -Wpedantic)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

oamr_add_transport_test(test_byte_ring)
oamr_add_transport_test(test_uart_rx)
oamr_add_transport_test(test_fdcan_rx)
oamr_add_transport_test(test_can_tx_tracker)
oamr_add_transport_test(test_can_tx_capacity)
oamr_add_transport_test(test_stage_seq)

# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_uros_tests LANGUAGES C)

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

add_library(oamr_uros_core STATIC ${REPO_ROOT}/firmware/uros/src/uros_sm.c ${REPO_ROOT}/firmware/uros/src/uros_alloc.c)
target_include_directories(oamr_uros_core PUBLIC ${REPO_ROOT}/firmware/uros/include)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_uros_core PRIVATE ${OAMR_STRICT})
endif()

add_executable(test_uros_sm test_uros_sm.c)
target_include_directories(test_uros_sm PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_uros_sm PRIVATE oamr_uros_core)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_uros_sm PRIVATE ${OAMR_STRICT} -Wno-float-equal)
endif()
add_test(NAME test_uros_sm COMMAND test_uros_sm)

# Range metadata and value rule shared by the board image and the SIL node.
add_executable(test_uros_range test_uros_range.c)
target_include_directories(test_uros_range PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common"
                           ${REPO_ROOT}/firmware/uros/include ${REPO_ROOT}/firmware/base_status/include
                           ${REPO_ROOT}/firmware/drive_core/include ${REPO_ROOT}/firmware/lift_link/include
                           ${REPO_ROOT}/firmware/common/include ${REPO_ROOT}/firmware/drive/include)
target_link_libraries(test_uros_range PRIVATE m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_uros_range PRIVATE ${OAMR_STRICT} -Wno-float-equal)
endif()
add_test(NAME test_uros_range COMMAND test_uros_range)

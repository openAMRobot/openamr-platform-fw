# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_imu_tests LANGUAGES C)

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

add_library(oamr_imu STATIC ${REPO_ROOT}/firmware/imu/src/icm42688.c)
target_include_directories(oamr_imu PUBLIC ${REPO_ROOT}/firmware/imu/include)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_imu PRIVATE ${OAMR_STRICT})
endif()

add_executable(test_icm42688 test_icm42688.c)
target_include_directories(test_icm42688 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_icm42688 PRIVATE oamr_imu m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_icm42688 PRIVATE ${OAMR_STRICT} -Wno-float-equal)
endif()
add_test(NAME test_icm42688 COMMAND test_icm42688)

set(BOARD "${REPO_ROOT}/boards/stm32/OpenAMRobot")
add_executable(test_app_imu test_app_imu.c "${BOARD}/App/Src/app_imu.c")
target_include_directories(test_app_imu PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    "${CMAKE_CURRENT_SOURCE_DIR}/fakes"
    "${BOARD}/App/Inc"
    "${REPO_ROOT}/firmware/base_status/include"
    "${REPO_ROOT}/firmware/common/include"
    "${REPO_ROOT}/firmware/drive/include"
    "${REPO_ROOT}/firmware/drive_core/include"
    "${REPO_ROOT}/firmware/lift_link/include")
target_link_libraries(test_app_imu PRIVATE oamr_imu)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_app_imu PRIVATE ${OAMR_STRICT})
endif()
add_test(NAME test_app_imu COMMAND test_app_imu)

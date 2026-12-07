# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

project(oamr_host_kinematics_tests LANGUAGES C)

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

add_library(oamr_swerve4 STATIC ${REPO_ROOT}/firmware/kinematics/swerve4/src/swerve4.c)
target_include_directories(oamr_swerve4 PUBLIC
    ${REPO_ROOT}/firmware/common/include
    ${REPO_ROOT}/firmware/kinematics/swerve4/include)
target_link_libraries(oamr_swerve4 PUBLIC m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_swerve4 PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow
                           -Wstrict-prototypes -Wpedantic -Wdouble-promotion)
endif()

add_executable(test_swerve4 test_swerve4.c)
target_include_directories(test_swerve4 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_swerve4 PRIVATE oamr_swerve4)
add_test(NAME test_swerve4 COMMAND test_swerve4)

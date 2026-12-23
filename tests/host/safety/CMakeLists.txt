# SPDX-License-Identifier: MIT
# Host tests of the lift permit producer, the motion interlock and the CTL-017 link (lane H, H723 phase 3).
cmake_minimum_required(VERSION 3.16)
project(oamr_host_safety_tests LANGUAGES C)

option(OAMR_SANITIZE "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang" AND OAMR_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()
enable_testing()
set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")

add_library(oamr_lift STATIC
    ${REPO_ROOT}/firmware/safety/src/base_permit.c
    ${REPO_ROOT}/firmware/safety/src/motion_interlock.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_link.c
    ${REPO_ROOT}/firmware/transport/src/can_tx_tracker.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_tx.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_blocking.c
    ${REPO_ROOT}/firmware/lift_link/src/lift_permit.c
    ${REPO_ROOT}/firmware/canopen/src/co_hb_consumer.c
    ${REPO_ROOT}/firmware/canopen/src/co_nmt_emcy.c
)
target_include_directories(oamr_lift PUBLIC
    ${REPO_ROOT}/firmware/safety/include
    ${REPO_ROOT}/firmware/lift_link/include
    ${REPO_ROOT}/firmware/transport/include
    ${REPO_ROOT}/firmware/canopen/include
    ${REPO_ROOT}/firmware/common/include
)
target_link_libraries(oamr_lift PUBLIC m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(oamr_lift PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic)
endif()

function(oamr_add_lift_test target)
    add_executable(${target} ${target}.c)
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")
    target_link_libraries(${target} PRIVATE oamr_lift)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

oamr_add_lift_test(test_base_permit)
oamr_add_lift_test(test_motion_interlock)
oamr_add_lift_test(test_lift_link)
oamr_add_lift_test(test_lift_tx)
oamr_add_lift_test(test_lift_blocking)
oamr_add_lift_test(test_lift_permit)
oamr_add_lift_test(test_arm_status)

# The text that describes the blocking set is read against the bits (the header and section 11 of the design document).
oamr_add_lift_test(test_lift_blocking_contract)
target_compile_definitions(test_lift_blocking_contract PRIVATE
    LIFT_BLOCKING_HEADER="${REPO_ROOT}/firmware/lift_link/include/oamr/lift_blocking.h"
    LIFT_PERMIT_DOC="${REPO_ROOT}/docs/safety/h723-lift-permit.md")

# The settings header (boards/stm32/OpenAMRobot/Config/oamr_lift_config.h): the defaults, and the refusals the compiler enforces.
set(LIFT_CONFIG_DIR "${REPO_ROOT}/boards/stm32/OpenAMRobot/Config")
add_executable(test_lift_config test_lift_config.c)
target_include_directories(test_lift_config PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common" "${LIFT_CONFIG_DIR}")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_lift_config PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic)
endif()
add_test(NAME test_lift_config COMMAND test_lift_config)

function(oamr_config_probe name expect_regex)
    # expect_regex empty: the header must compile; otherwise it must be refused with a message that matches.
    add_test(NAME ${name} COMMAND "${CMAKE_C_COMPILER}" -std=c11 -fsyntax-only -I "${LIFT_CONFIG_DIR}" ${ARGN}
             "${CMAKE_CURRENT_SOURCE_DIR}/lift_config_probe.c")
    if("${expect_regex}" STREQUAL "")
        set_tests_properties(${name} PROPERTIES FAIL_REGULAR_EXPRESSION "error")
    else()
        set_tests_properties(${name} PROPERTIES PASS_REGULAR_EXPRESSION "${expect_regex}")
    endif()
endfunction()
oamr_config_probe(config_defaults_compile "")
oamr_config_probe(config_bench_profile_alone_compiles "" -DOAMR_BENCH_NO_ARMS_BUILD=1)
oamr_config_probe(config_deploy_profile_alone_compiles "" -DOAMR_DEPLOY_PROFILE_BUILD=1)
oamr_config_probe(config_bench_profile_in_deploy_is_refused "refused in the deploy profile" -DOAMR_BENCH_NO_ARMS_BUILD=1 -DOAMR_DEPLOY_PROFILE_BUILD=1)
oamr_config_probe(config_bench_value_other_than_0_or_1_is_refused "are 0 or 1" -DOAMR_BENCH_NO_ARMS_BUILD=2)
oamr_config_probe(config_period_below_range_is_refused "OAMR_LIFT_PERMIT_PERIOD_MS is outside" -DOAMR_LIFT_PERMIT_PERIOD_MS_BUILD=5)
oamr_config_probe(config_period_above_range_is_refused "OAMR_LIFT_PERMIT_PERIOD_MS is outside" -DOAMR_LIFT_PERMIT_PERIOD_MS_BUILD=101)
oamr_config_probe(config_removed_stop_hold_is_refused "no longer exist" -DOAMR_LIFT_STOP_HOLD_MS_BUILD=500)
oamr_config_probe(config_removed_stop_wheel_limit_is_refused "no longer exist" -DOAMR_LIFT_STOP_WHEEL_MRPM_BUILD=1000)
oamr_config_probe(config_removed_wheel_stale_is_refused "no longer exist" -DOAMR_LIFT_WHEEL_STALE_MS_BUILD=100)
oamr_config_probe(config_stale_time_under_two_periods_is_refused "must cover at least two permit periods" -DOAMR_LIFT_PERMIT_STALE_MS_BUILD=80)

# The driver that replays the vectors of tests/spec/vectors (run by tests/spec/test_permit_vectors.py): built here too, with the same flags
add_executable(permit_vector_driver permit_vector_driver.c)
target_link_libraries(permit_vector_driver PRIVATE oamr_lift)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(permit_vector_driver PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes)
endif()

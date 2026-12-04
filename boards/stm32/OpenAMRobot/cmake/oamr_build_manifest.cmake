# SPDX-License-Identifier: MIT
option(OAMR_ZLAC_DEVELOPMENT_CALIBRATION "Use provisional Option A laboratory values" OFF)
set(OAMR_BUILD_MODE "profile_default")
set(OAMR_UNCONFIRMED_REQUIRED_JSON "[]")
if(OAMR_DRIVE_PROFILE STREQUAL "zltech_canopen")
    set(OAMR_UNCONFIRMED_REQUIRED_JSON
        "[\"track\", \"loaded_radius\", \"encoder_scale_and_gear\", \"wheel_signs\", \"speed_units\", \"fitted_limits\", \"zlac_v4_2_settings\"]")
    if(NOT OAMR_ZLAC_DEVELOPMENT_CALIBRATION)
        message(FATAL_ERROR
            "Unconfirmed required Option A calibration: ${OAMR_UNCONFIRMED_REQUIRED_JSON}. "
            "Use OAMR_ZLAC_DEVELOPMENT_CALIBRATION=ON for development images.")
    endif()
    set(OAMR_BUILD_MODE "development_calibration")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE OAMR_ZLAC_DEVELOPMENT_CALIBRATION=1)
    message(STATUS "Option A development calibration (see docs/guides/build-profiles.md)")
endif()

file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/build-profile.json" CONTENT
    "{\n  \"drive_profile\": \"${OAMR_DRIVE_PROFILE}\",\n  \"configuration\": \"$<CONFIG>\",\n  \"build_mode\": \"${OAMR_BUILD_MODE}\",\n  \"unconfirmed_required\": ${OAMR_UNCONFIRMED_REQUIRED_JSON}\n}\n")

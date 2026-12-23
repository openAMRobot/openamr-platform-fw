/* SPDX-License-Identifier: MIT */
#include "oamr/drive_backend.h"

const char *oamr_drive_profile_name(oamr_drive_profile_t profile)
{
    switch (profile) {
    case OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN:
        return "zltech_canopen";
    case OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER:
        return "zd_pwm_encoder";
    case OAMR_DRIVE_PROFILE_SWERVE4:
        return "swerve4";
    case OAMR_DRIVE_PROFILE_INVALID:
    default:
        return "invalid";
    }
}

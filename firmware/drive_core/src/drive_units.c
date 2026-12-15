/* SPDX-License-Identifier: MIT */
#include "oamr/drive_units.h"

#include <math.h>
#include <stddef.h>

bool oamr_drive_units_valid(const oamr_drive_units_t *units)
{
    return units != NULL && units->target_divisor >= 1u && units->feedback_divisor >= 1u &&
           isfinite(units->max_target_rpm) && units->max_target_rpm > 0.0f &&
           units->max_target_rpm * (float)units->target_divisor < 2.0e9f;
}

oamr_status_t oamr_drive_units_rad_s_to_target(const oamr_drive_units_t *units,
                                               float wheel_rad_s, int32_t *out)
{
    float rpm;
    float counts;
    float limit;
    oamr_status_t status = OAMR_STATUS_OK;

    if (out == NULL) {
        return OAMR_STATUS_INVALID;
    }
    *out = 0;
    if (!oamr_drive_units_valid(units) || !isfinite(wheel_rad_s)) {
        return OAMR_STATUS_INVALID;
    }
    rpm = wheel_rad_s / OAMR_RAD_S_PER_RPM;
    if (rpm > units->max_target_rpm) {
        rpm = units->max_target_rpm;
        status = OAMR_STATUS_OVERFLOW;
    } else if (rpm < -units->max_target_rpm) {
        rpm = -units->max_target_rpm;
        status = OAMR_STATUS_OVERFLOW;
    }
    counts = roundf(rpm * (float)units->target_divisor);
    limit = units->max_target_rpm * (float)units->target_divisor;
    if (counts > limit) {
        counts = floorf(limit);
    } else if (counts < -limit) {
        counts = -floorf(limit);
    }
    *out = (int32_t)counts;
    return status;
}

oamr_status_t oamr_drive_units_feedback_to_rad_s(const oamr_drive_units_t *units,
                                                 int32_t raw, float *wheel_rad_s)
{
    if (wheel_rad_s == NULL) {
        return OAMR_STATUS_INVALID;
    }
    *wheel_rad_s = 0.0f;
    if (!oamr_drive_units_valid(units)) {
        return OAMR_STATUS_INVALID;
    }
    *wheel_rad_s = ((float)raw / (float)units->feedback_divisor) * OAMR_RAD_S_PER_RPM;
    return OAMR_STATUS_OK;
}

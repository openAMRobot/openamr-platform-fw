/* SPDX-License-Identifier: MIT */
#include "oamr/maxsonar_profile.h"

#include <stddef.h>

const oamr_maxsonar_profile_t oamr_maxsonar_mb1240 = {
    .model = "MB1240",
    .min_range_cm = 0u,      /* TODO(Evans): MB1240 datasheet */
    .max_range_cm = 0u,      /* TODO(Evans): MB1240 datasheet */
    .reading_period_us = 0u, /* TODO(Evans): MB1240 datasheet */
    .trigger_pulse_us = 0u,  /* TODO(Evans): MB1240 datasheet */
    .field_of_view_rad = 0.0f,
};

bool oamr_maxsonar_limits_known(const oamr_maxsonar_profile_t *profile)
{
    return profile != NULL && profile->min_range_cm > 0u &&
           profile->max_range_cm > profile->min_range_cm && profile->max_range_cm <= 999u;
}

oamr_maxsonar_class_t oamr_maxsonar_classify(const oamr_maxsonar_profile_t *profile,
                                             uint16_t range_cm)
{
    if (!oamr_maxsonar_limits_known(profile)) {
        return OAMR_MAXSONAR_UNKNOWN;
    }
    if (range_cm < profile->min_range_cm) {
        return OAMR_MAXSONAR_BELOW_MIN;
    }
    if (range_cm >= profile->max_range_cm) {
        return OAMR_MAXSONAR_AT_MAX;
    }
    return OAMR_MAXSONAR_IN_RANGE;
}

uint64_t oamr_maxsonar_reading_timeout_us(const oamr_maxsonar_profile_t *profile,
                                          uint64_t margin_us, uint64_t fallback_us)
{
    if (profile == NULL || profile->reading_period_us == 0u) {
        return fallback_us;
    }
    return (uint64_t)profile->reading_period_us + margin_us;
}

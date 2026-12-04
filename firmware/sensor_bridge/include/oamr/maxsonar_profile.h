/* SPDX-License-Identifier: MIT */
#ifndef OAMR_MAXSONAR_PROFILE_H
#define OAMR_MAXSONAR_PROFILE_H

/*
 * MaxBotix serial sonar model profile.
 *
 * The board was designed and its receiver written for the MB7060
 * (oamr/mb7060.h: 'R', one to three ASCII digits, CR; trigger high >= 20 us;
 * PR4_SENSOR_VERIFICATION.md cites the MB7060/MB7070 datasheet). The selected
 * hardware is the MB1240 (rc2 firmware requirements H7: four MB1240 on UART4,
 * UART5, UART7, UART8, receive-only, inverted, 9600).
 *
 * The repository holds no MB1240 datasheet, so this file does not state MB1240
 * range limits, reading period or beam width. They are parameters of the
 * profile, zero (unset) until the firmware owner fills them from the MB1240
 * datasheet or a bench measurement. With them unset the published Range is
 * NaN (unknown), as before this change. The receiver (oamr/mb7060.h) is
 * shared: it accepts any 'R' + 1..3 digits + CR, which bounds every model's
 * value to 0..999 in the model's unit. That the MB1240 sends this frame in
 * centimetres at 9600 baud is listed as a bench check, not claimed here.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *model;           /* "MB1240" */
    uint16_t min_range_cm;       /* 0 = unset. TODO(Evans): datasheet */
    uint16_t max_range_cm;       /* 0 = unset; <= 999 (frame grammar). TODO(Evans) */
    uint32_t reading_period_us;  /* sensor's reading interval; 0 = unset. TODO(Evans) */
    uint32_t trigger_pulse_us;   /* trigger pin high time; 0 = unset. TODO(Evans) */
    float field_of_view_rad;     /* Range message; 0 = unset. TODO(Evans) */
} oamr_maxsonar_profile_t;

typedef enum {
    OAMR_MAXSONAR_UNKNOWN = 0, /* profile range limits unset or invalid */
    OAMR_MAXSONAR_IN_RANGE,
    OAMR_MAXSONAR_BELOW_MIN,   /* reported value under the model's minimum */
    OAMR_MAXSONAR_AT_MAX       /* at or above the model's maximum: no target */
} oamr_maxsonar_class_t;

/* The selected hardware. Numeric fields unset; see above. */
extern const oamr_maxsonar_profile_t oamr_maxsonar_mb1240;

/* Range limits usable: both set, min < max, max <= 999. */
bool oamr_maxsonar_limits_known(const oamr_maxsonar_profile_t *profile);

/* Classify a parsed value. Does not decide obstacle presence or safety. */
oamr_maxsonar_class_t oamr_maxsonar_classify(const oamr_maxsonar_profile_t *profile,
                                             uint16_t range_cm);

/* Reading timeout for the sequential scheduler: the profile's reading period
 * plus margin_us when set, else fallback_us (the provisional board value). */
uint64_t oamr_maxsonar_reading_timeout_us(const oamr_maxsonar_profile_t *profile,
                                          uint64_t margin_us, uint64_t fallback_us);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_MAXSONAR_PROFILE_H */

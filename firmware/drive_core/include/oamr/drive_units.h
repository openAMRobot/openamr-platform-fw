/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DRIVE_UNITS_H
#define OAMR_DRIVE_UNITS_H

#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Wheel speed (rad/s) to drive units and back. Drive-neutral: the ZLAC
 * backend passes its numbers, a future backend passes its own.
 *
 * Target unit: 1 / target_divisor rev/min. For the ZLAC8015D the target object
 * is in r/min and object 2026h:05 ("given speed resolution", vendor CANopen
 * routine V1.07 p.36) divides that unit: 1 -> 1 r/min, 2 -> 0.5 r/min, ...
 * The divisor is read back from the drive; it is never assumed.
 * Feedback unit: 1 / feedback_divisor rev/min (ZLAC 606Ch: 0.1 r/min, so 10).
 * max_target_rpm: magnitude limit of the target in rev/min (ZLAC: 1000).
 */
typedef struct {
    uint32_t target_divisor;   /* >= 1 */
    uint32_t feedback_divisor; /* >= 1 */
    float max_target_rpm;      /* > 0 */
} oamr_drive_units_t;

#define OAMR_RAD_S_PER_RPM 0.10471975511965977f /* 2 pi / 60 */

bool oamr_drive_units_valid(const oamr_drive_units_t *units);

/* Round to nearest. A value beyond +-max_target_rpm is clamped and the call
 * returns OVERFLOW (the output is the clamped value). Non-finite input or bad
 * units: INVALID and *out = 0. */
oamr_status_t oamr_drive_units_rad_s_to_target(const oamr_drive_units_t *units,
                                               float wheel_rad_s, int32_t *out);

/* Feedback raw value to rad/s. */
oamr_status_t oamr_drive_units_feedback_to_rad_s(const oamr_drive_units_t *units,
                                                 int32_t raw, float *wheel_rad_s);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DRIVE_UNITS_H */

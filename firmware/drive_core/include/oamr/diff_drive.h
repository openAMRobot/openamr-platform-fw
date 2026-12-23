/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DIFF_DRIVE_H
#define OAMR_DIFF_DRIVE_H

#include "oamr/status.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Differential-drive kinematics, REP 103/105 conventions: x forward, y left,
 * angular z counter-clockwise positive, wheel speeds in rad/s and positive
 * when the wheel rolls the robot forward. The board or the backend applies the
 * per-axis sign of the drive; nothing here knows it.
 *
 * Geometry has no default. Both values must be finite and > 0, otherwise every
 * call returns OAMR_STATUS_INVALID and writes zero outputs.
 */
typedef struct {
    float wheel_radius_m; /* loaded rolling radius */
    float track_m;        /* distance between the two wheel contact centres */
} oamr_diff_geometry_t;

typedef struct {
    float linear_mps;  /* body x */
    float angular_rps; /* body yaw rate, rad/s */
} oamr_twist_t;

typedef struct {
    float left_rad_s;
    float right_rad_s;
} oamr_wheel_speeds_t;

bool oamr_diff_geometry_valid(const oamr_diff_geometry_t *geometry);

/* v_l = (v - w * b / 2) / r, v_r = (v + w * b / 2) / r. Non-finite input is
 * INVALID with zero output. */
oamr_status_t oamr_diff_inverse(const oamr_diff_geometry_t *geometry,
                                const oamr_twist_t *twist,
                                oamr_wheel_speeds_t *wheels);

/* v = r (w_l + w_r) / 2, w = r (w_r - w_l) / b. */
oamr_status_t oamr_diff_forward(const oamr_diff_geometry_t *geometry,
                                const oamr_wheel_speeds_t *wheels,
                                oamr_twist_t *twist);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DIFF_DRIVE_H */

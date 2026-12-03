/* SPDX-License-Identifier: MIT */
#ifndef OAMR_MOTION_LIMITS_H
#define OAMR_MOTION_LIMITS_H

#include "oamr/diff_drive.h"
#include "oamr/status.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Speed ceilings and acceleration limits as a pure rate limiter. It shapes a
 * command; it does not decide whether a command may be executed. Command
 * freshness and every stop decision belong to the safety hooks
 * (oamr/drive_safety_hooks.h), not to this module.
 *
 * The 0.5 m/s linear ceiling is a compile-time constant (P-03, rc.2 hardware
 * fact H13). A configuration may lower it, never raise it: a configured value
 * above the constant is rejected by oamr_motion_limits_valid().
 */
#define OAMR_LINEAR_CEILING_MPS 0.5f

typedef struct {
    float max_linear_mps;        /* <= OAMR_LINEAR_CEILING_MPS */
    float max_angular_rps;       /* TODO(Evans): no recorded value */
    float max_wheel_rim_mps;     /* per-wheel rim speed ceiling, <= OAMR_LINEAR_CEILING_MPS */
    float linear_accel_mps2;     /* speeding up; TODO(Evans): no recorded value */
    float linear_decel_mps2;     /* slowing down; travel 1.5 m/s2 (P-03 item 30 A6) */
    float angular_accel_rps2;    /* speeding up; TODO(Evans): no recorded value */
    float angular_decel_rps2;    /* slowing down; TODO(Evans): no recorded value */
} oamr_motion_limits_t;

/* Every field finite and > 0, linear and rim ceilings <= the constant. */
bool oamr_motion_limits_valid(const oamr_motion_limits_t *limits);

/* Clamp a twist to the linear and angular ceilings. Non-finite components
 * become 0 and the call returns INVALID. Returns OK otherwise (also when it
 * clamped; *clamped tells, may be NULL). */
oamr_status_t oamr_motion_clamp_twist(const oamr_motion_limits_t *limits,
                                      const oamr_twist_t *in, oamr_twist_t *out,
                                      bool *clamped);

/* Move previous toward target by at most the acceleration (|value| growing
 * with the same sign) or deceleration (|value| shrinking, or a sign change,
 * which first decelerates to zero) times dt_s. dt_s must be finite and >= 0;
 * otherwise out = previous and INVALID. */
oamr_status_t oamr_motion_rate_limit(const oamr_motion_limits_t *limits,
                                     const oamr_twist_t *previous,
                                     const oamr_twist_t *target, float dt_s,
                                     oamr_twist_t *out);

/* Scale both wheels by the same factor so that no wheel rim speed
 * (|w| * radius) exceeds max_wheel_rim_mps. Keeps the turn radius. */
oamr_status_t oamr_motion_limit_wheels(const oamr_motion_limits_t *limits,
                                       const oamr_diff_geometry_t *geometry,
                                       oamr_wheel_speeds_t *wheels, bool *scaled);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_MOTION_LIMITS_H */

/* SPDX-License-Identifier: MIT */
#include "oamr/motion_limits.h"

#include <math.h>
#include <stddef.h>

static bool positive_finite(float value)
{
    return isfinite(value) && value > 0.0f;
}

bool oamr_motion_limits_valid(const oamr_motion_limits_t *limits)
{
    return limits != NULL && positive_finite(limits->max_linear_mps) &&
           limits->max_linear_mps <= OAMR_LINEAR_CEILING_MPS &&
           positive_finite(limits->max_angular_rps) &&
           positive_finite(limits->max_wheel_rim_mps) &&
           limits->max_wheel_rim_mps <= OAMR_LINEAR_CEILING_MPS &&
           positive_finite(limits->linear_accel_mps2) &&
           positive_finite(limits->linear_decel_mps2) &&
           positive_finite(limits->angular_accel_rps2) &&
           positive_finite(limits->angular_decel_rps2);
}

static float clamp_abs(float value, float limit, bool *clamped)
{
    if (value > limit) {
        *clamped = true;
        return limit;
    }
    if (value < -limit) {
        *clamped = true;
        return -limit;
    }
    return value;
}

oamr_status_t oamr_motion_clamp_twist(const oamr_motion_limits_t *limits,
                                      const oamr_twist_t *in, oamr_twist_t *out,
                                      bool *clamped)
{
    bool hit = false;

    if (clamped != NULL) {
        *clamped = false;
    }
    if (out == NULL) {
        return OAMR_STATUS_INVALID;
    }
    out->linear_mps = 0.0f;
    out->angular_rps = 0.0f;
    if (!oamr_motion_limits_valid(limits) || in == NULL || !isfinite(in->linear_mps) ||
        !isfinite(in->angular_rps)) {
        return OAMR_STATUS_INVALID;
    }
    out->linear_mps = clamp_abs(in->linear_mps, limits->max_linear_mps, &hit);
    out->angular_rps = clamp_abs(in->angular_rps, limits->max_angular_rps, &hit);
    if (clamped != NULL) {
        *clamped = hit;
    }
    return OAMR_STATUS_OK;
}

static float step_axis(float previous, float target, float accel, float decel, float dt_s)
{
    float next;

    if (previous == target) {
        return target;
    }
    if (previous != 0.0f && (target == 0.0f || (previous > 0.0f) != (target > 0.0f) ||
                             fabsf(target) < fabsf(previous))) {
        /* Slowing down (towards zero, or through zero first). */
        float floor_value = ((previous > 0.0f) == (target > 0.0f) && target != 0.0f)
                                ? target
                                : 0.0f;
        float step = decel * dt_s;
        if (previous > 0.0f) {
            next = previous - step;
            return next < floor_value ? floor_value : next;
        }
        next = previous + step;
        return next > floor_value ? floor_value : next;
    }
    /* Speeding up from previous (zero or same sign) towards target. */
    if (target > previous) {
        next = previous + accel * dt_s;
        return next > target ? target : next;
    }
    next = previous - accel * dt_s;
    return next < target ? target : next;
}

oamr_status_t oamr_motion_rate_limit(const oamr_motion_limits_t *limits,
                                     const oamr_twist_t *previous,
                                     const oamr_twist_t *target, float dt_s,
                                     oamr_twist_t *out)
{
    if (out == NULL) {
        return OAMR_STATUS_INVALID;
    }
    if (previous == NULL || !isfinite(previous->linear_mps) ||
        !isfinite(previous->angular_rps)) {
        out->linear_mps = 0.0f;
        out->angular_rps = 0.0f;
        return OAMR_STATUS_INVALID;
    }
    *out = *previous;
    if (!oamr_motion_limits_valid(limits) || target == NULL || !isfinite(target->linear_mps) ||
        !isfinite(target->angular_rps) || !isfinite(dt_s) || dt_s < 0.0f) {
        return OAMR_STATUS_INVALID;
    }
    out->linear_mps = step_axis(previous->linear_mps, target->linear_mps,
                                limits->linear_accel_mps2, limits->linear_decel_mps2, dt_s);
    out->angular_rps = step_axis(previous->angular_rps, target->angular_rps,
                                 limits->angular_accel_rps2, limits->angular_decel_rps2, dt_s);
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_motion_limit_wheels(const oamr_motion_limits_t *limits,
                                       const oamr_diff_geometry_t *geometry,
                                       oamr_wheel_speeds_t *wheels, bool *scaled)
{
    float largest_rim;

    if (scaled != NULL) {
        *scaled = false;
    }
    if (wheels == NULL) {
        return OAMR_STATUS_INVALID;
    }
    if (!oamr_motion_limits_valid(limits) || !oamr_diff_geometry_valid(geometry) ||
        !isfinite(wheels->left_rad_s) || !isfinite(wheels->right_rad_s)) {
        wheels->left_rad_s = 0.0f;
        wheels->right_rad_s = 0.0f;
        return OAMR_STATUS_INVALID;
    }
    largest_rim = fmaxf(fabsf(wheels->left_rad_s), fabsf(wheels->right_rad_s)) *
                  geometry->wheel_radius_m;
    if (largest_rim > limits->max_wheel_rim_mps) {
        float factor = limits->max_wheel_rim_mps / largest_rim;
        wheels->left_rad_s *= factor;
        wheels->right_rad_s *= factor;
        if (scaled != NULL) {
            *scaled = true;
        }
    }
    return OAMR_STATUS_OK;
}

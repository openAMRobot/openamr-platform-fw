/* SPDX-License-Identifier: MIT */
#include "oamr/swerve4.h"

#include <math.h>
#include <stddef.h>

#define SW_PI 3.14159265358979f
#define SW_TWO_PI 6.28318530717959f
#define SW_HALF_PI 1.57079632679490f

float oamr_swerve4_wrap_angle(float angle_rad)
{
    float a;

    if (!isfinite(angle_rad)) {
        return 0.0f;
    }
    a = fmodf(angle_rad, SW_TWO_PI);
    if (a > SW_PI) {
        a -= SW_TWO_PI;
    } else if (a <= -SW_PI) {
        a += SW_TWO_PI;
    }
    return a;
}

bool oamr_swerve4_geometry_valid(const oamr_swerve4_geometry_t *g)
{
    unsigned i;
    unsigned j;
    float sx = 0.0f;
    float sy = 0.0f;
    float spread = 0.0f;

    if (g == NULL || !isfinite(g->max_wheel_mps) || g->max_wheel_mps <= 0.0f) {
        return false;
    }
    for (i = 0u; i < OAMR_SWERVE4_MODULES; ++i) {
        if (!isfinite(g->module[i].x_m) || !isfinite(g->module[i].y_m)) {
            return false;
        }
        for (j = i + 1u; j < OAMR_SWERVE4_MODULES; ++j) {
            if (g->module[i].x_m == g->module[j].x_m && g->module[i].y_m == g->module[j].y_m) {
                return false;
            }
        }
        sx += g->module[i].x_m;
        sy += g->module[i].y_m;
    }
    sx /= (float)OAMR_SWERVE4_MODULES;
    sy /= (float)OAMR_SWERVE4_MODULES;
    for (i = 0u; i < OAMR_SWERVE4_MODULES; ++i) {
        float dx = g->module[i].x_m - sx;
        float dy = g->module[i].y_m - sy;
        spread += dx * dx + dy * dy;
    }
    return spread > 1.0e-6f;
}

oamr_swerve4_module_state_t oamr_swerve4_optimise(oamr_swerve4_module_state_t target,
                                                  float current_angle_rad)
{
    float delta = oamr_swerve4_wrap_angle(target.angle_rad - current_angle_rad);

    if (fabsf(delta) > SW_HALF_PI) {
        target.angle_rad = oamr_swerve4_wrap_angle(target.angle_rad + SW_PI);
        target.speed_mps = -target.speed_mps;
    }
    return target;
}

oamr_status_t oamr_swerve4_inverse(const oamr_swerve4_geometry_t *g,
                                   const oamr_swerve4_twist_t *t,
                                   const oamr_swerve4_module_state_t *previous,
                                   oamr_swerve4_module_state_t out[OAMR_SWERVE4_MODULES],
                                   bool *scaled)
{
    unsigned i;
    float largest = 0.0f;

    if (scaled != NULL) {
        *scaled = false;
    }
    if (out == NULL) {
        return OAMR_STATUS_INVALID;
    }
    for (i = 0u; i < OAMR_SWERVE4_MODULES; ++i) {
        out[i].angle_rad = previous != NULL ? oamr_swerve4_wrap_angle(previous[i].angle_rad)
                                            : 0.0f;
        out[i].speed_mps = 0.0f;
    }
    if (!oamr_swerve4_geometry_valid(g) || t == NULL || !isfinite(t->vx_mps) ||
        !isfinite(t->vy_mps) || !isfinite(t->wz_rps)) {
        return OAMR_STATUS_INVALID;
    }
    for (i = 0u; i < OAMR_SWERVE4_MODULES; ++i) {
        float vx = t->vx_mps - t->wz_rps * g->module[i].y_m;
        float vy = t->vy_mps + t->wz_rps * g->module[i].x_m;
        float speed = sqrtf(vx * vx + vy * vy);
        if (speed > 1.0e-6f) {
            out[i].angle_rad = atan2f(vy, vx);
            out[i].speed_mps = speed;
        }
        if (speed > largest) {
            largest = speed;
        }
    }
    if (largest > g->max_wheel_mps) {
        float factor = g->max_wheel_mps / largest;
        for (i = 0u; i < OAMR_SWERVE4_MODULES; ++i) {
            out[i].speed_mps *= factor;
        }
        if (scaled != NULL) {
            *scaled = true;
        }
    }
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_swerve4_forward(const oamr_swerve4_geometry_t *g,
                                   const oamr_swerve4_module_state_t in[OAMR_SWERVE4_MODULES],
                                   oamr_swerve4_twist_t *twist)
{
    /* Normal equations of the 8x3 system, solved about the module centroid
     * where they decouple: vx, vy = mean; wz = sum(x' vy - y' vx) / sum(r'^2). */
    unsigned i;
    float cx = 0.0f;
    float cy = 0.0f;
    float mvx = 0.0f;
    float mvy = 0.0f;
    float num = 0.0f;
    float den = 0.0f;
    float vx[OAMR_SWERVE4_MODULES];
    float vy[OAMR_SWERVE4_MODULES];

    if (twist == NULL) {
        return OAMR_STATUS_INVALID;
    }
    twist->vx_mps = 0.0f;
    twist->vy_mps = 0.0f;
    twist->wz_rps = 0.0f;
    if (!oamr_swerve4_geometry_valid(g) || in == NULL) {
        return OAMR_STATUS_INVALID;
    }
    for (i = 0u; i < OAMR_SWERVE4_MODULES; ++i) {
        if (!isfinite(in[i].angle_rad) || !isfinite(in[i].speed_mps)) {
            return OAMR_STATUS_INVALID;
        }
        vx[i] = in[i].speed_mps * cosf(in[i].angle_rad);
        vy[i] = in[i].speed_mps * sinf(in[i].angle_rad);
        cx += g->module[i].x_m;
        cy += g->module[i].y_m;
        mvx += vx[i];
        mvy += vy[i];
    }
    cx /= (float)OAMR_SWERVE4_MODULES;
    cy /= (float)OAMR_SWERVE4_MODULES;
    mvx /= (float)OAMR_SWERVE4_MODULES;
    mvy /= (float)OAMR_SWERVE4_MODULES;
    for (i = 0u; i < OAMR_SWERVE4_MODULES; ++i) {
        float x = g->module[i].x_m - cx;
        float y = g->module[i].y_m - cy;
        num += x * (vy[i] - mvy) - y * (vx[i] - mvx);
        den += x * x + y * y;
    }
    twist->wz_rps = num / den;
    /* Translate the centroid velocity back to the base_link origin. */
    twist->vx_mps = mvx + twist->wz_rps * cy;
    twist->vy_mps = mvy - twist->wz_rps * cx;
    return OAMR_STATUS_OK;
}

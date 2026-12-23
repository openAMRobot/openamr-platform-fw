/* SPDX-License-Identifier: MIT */
#include "oamr/diff_odometry.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define OAMR_TWO_PI 6.283185307179586
#define OAMR_PI 3.141592653589793

bool oamr_odometry_config_valid(const oamr_odometry_config_t *config)
{
    return config != NULL && oamr_diff_geometry_valid(&config->geometry) &&
           isfinite(config->counts_per_rev) && config->counts_per_rev > 0.0f &&
           config->max_delta_counts > 0u && config->max_delta_counts <= (uint32_t)INT32_MAX;
}

oamr_status_t oamr_odometry_init(oamr_odometry_t *odometry, const oamr_odometry_config_t *config)
{
    if (odometry == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(odometry, 0, sizeof(*odometry));
    if (!oamr_odometry_config_valid(config)) {
        return OAMR_STATUS_INVALID;
    }
    odometry->config = *config;
    odometry->configured = true;
    return OAMR_STATUS_OK;
}

void oamr_odometry_reset_reference(oamr_odometry_t *odometry)
{
    if (odometry != NULL) {
        odometry->have_reference = false;
    }
}

static int32_t wrap_delta(int32_t now, int32_t before)
{
    /* Two's-complement modular difference without signed overflow. */
    uint32_t diff = (uint32_t)now - (uint32_t)before;
    if (diff <= (uint32_t)INT32_MAX) {
        return (int32_t)diff;
    }
    return -(int32_t)(~diff) - 1;
}

static double wrap_angle(double angle)
{
    angle = fmod(angle, OAMR_TWO_PI);
    if (angle > OAMR_PI) {
        angle -= OAMR_TWO_PI;
    } else if (angle <= -OAMR_PI) {
        angle += OAMR_TWO_PI;
    }
    return angle;
}

static uint32_t magnitude(int32_t value)
{
    return value < 0 ? (uint32_t)0u - (uint32_t)value : (uint32_t)value;
}

oamr_status_t oamr_odometry_update(oamr_odometry_t *odometry, int32_t left_counts,
                                   int32_t right_counts, oamr_twist_t *delta)
{
    int32_t dl;
    int32_t dr;
    double metres_per_count;
    double sl;
    double sr;
    double ds;
    double dth;
    double heading;

    if (delta != NULL) {
        delta->linear_mps = 0.0f;
        delta->angular_rps = 0.0f;
    }
    if (odometry == NULL || !odometry->configured) {
        return OAMR_STATUS_INVALID;
    }
    if (!odometry->have_reference) {
        odometry->last_left = left_counts;
        odometry->last_right = right_counts;
        odometry->have_reference = true;
        return OAMR_STATUS_OK;
    }
    dl = wrap_delta(left_counts, odometry->last_left);
    dr = wrap_delta(right_counts, odometry->last_right);
    odometry->last_left = left_counts;
    odometry->last_right = right_counts;
    if (magnitude(dl) > odometry->config.max_delta_counts ||
        magnitude(dr) > odometry->config.max_delta_counts) {
        odometry->jumps_rejected += 1u;
        return OAMR_STATUS_ERROR;
    }
    metres_per_count = OAMR_TWO_PI * (double)odometry->config.geometry.wheel_radius_m /
                       (double)odometry->config.counts_per_rev;
    sl = (double)dl * metres_per_count;
    sr = (double)dr * metres_per_count;
    ds = 0.5 * (sl + sr);
    dth = (sr - sl) / (double)odometry->config.geometry.track_m;
    heading = odometry->pose.yaw_rad + 0.5 * dth;
    if (fabs(dth) < 1.0e-9) {
        odometry->pose.x_m += ds * cos(heading);
        odometry->pose.y_m += ds * sin(heading);
    } else {
        /* Exact arc: chord length 2 R sin(dth / 2) along the mid heading. */
        double chord = 2.0 * (ds / dth) * sin(0.5 * dth);
        odometry->pose.x_m += chord * cos(heading);
        odometry->pose.y_m += chord * sin(heading);
    }
    odometry->pose.yaw_rad = wrap_angle(odometry->pose.yaw_rad + dth);
    odometry->pose.distance_m += fabs(ds);
    odometry->updates += 1u;
    if (delta != NULL) {
        delta->linear_mps = (float)ds;
        delta->angular_rps = (float)dth;
    }
    return OAMR_STATUS_OK;
}

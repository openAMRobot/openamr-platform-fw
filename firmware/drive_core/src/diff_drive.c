/* SPDX-License-Identifier: MIT */
#include "oamr/diff_drive.h"

#include <math.h>
#include <stddef.h>

bool oamr_diff_geometry_valid(const oamr_diff_geometry_t *geometry)
{
    return geometry != NULL && isfinite(geometry->wheel_radius_m) &&
           isfinite(geometry->track_m) && geometry->wheel_radius_m > 0.0f &&
           geometry->track_m > 0.0f;
}

oamr_status_t oamr_diff_inverse(const oamr_diff_geometry_t *geometry,
                                const oamr_twist_t *twist,
                                oamr_wheel_speeds_t *wheels)
{
    float half_turn;

    if (wheels == NULL) {
        return OAMR_STATUS_INVALID;
    }
    wheels->left_rad_s = 0.0f;
    wheels->right_rad_s = 0.0f;
    if (!oamr_diff_geometry_valid(geometry) || twist == NULL ||
        !isfinite(twist->linear_mps) || !isfinite(twist->angular_rps)) {
        return OAMR_STATUS_INVALID;
    }
    half_turn = twist->angular_rps * geometry->track_m * 0.5f;
    wheels->left_rad_s = (twist->linear_mps - half_turn) / geometry->wheel_radius_m;
    wheels->right_rad_s = (twist->linear_mps + half_turn) / geometry->wheel_radius_m;
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_diff_forward(const oamr_diff_geometry_t *geometry,
                                const oamr_wheel_speeds_t *wheels,
                                oamr_twist_t *twist)
{
    if (twist == NULL) {
        return OAMR_STATUS_INVALID;
    }
    twist->linear_mps = 0.0f;
    twist->angular_rps = 0.0f;
    if (!oamr_diff_geometry_valid(geometry) || wheels == NULL ||
        !isfinite(wheels->left_rad_s) || !isfinite(wheels->right_rad_s)) {
        return OAMR_STATUS_INVALID;
    }
    twist->linear_mps =
        geometry->wheel_radius_m * (wheels->left_rad_s + wheels->right_rad_s) * 0.5f;
    twist->angular_rps =
        geometry->wheel_radius_m * (wheels->right_rad_s - wheels->left_rad_s) / geometry->track_m;
    return OAMR_STATUS_OK;
}

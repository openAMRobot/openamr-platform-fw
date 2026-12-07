/* SPDX-License-Identifier: MIT */
#ifndef OAMR_SWERVE4_H
#define OAMR_SWERVE4_H

/*
 * Four steerable wheel modules: cycle 3 groundwork. Host-tested only, linked
 * into no board image (the swerve4 build profile stops the board build).
 *
 * Frame: REP 103 base_link, x forward, y left, yaw counter-clockwise. Module
 * angles in rad, 0 = wheel rolling along +x, counter-clockwise positive,
 * wrapped to (-pi, pi]. Wheel speeds in m/s at the rim (the backend converts).
 */

#include "oamr/status.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_SWERVE4_MODULES 4u

typedef struct {
    float x_m; /* module steering axis position in base_link */
    float y_m;
} oamr_swerve4_module_pos_t;

typedef struct {
    oamr_swerve4_module_pos_t module[OAMR_SWERVE4_MODULES];
    float max_wheel_mps; /* > 0; normalisation ceiling */
} oamr_swerve4_geometry_t;

typedef struct {
    float vx_mps;
    float vy_mps;
    float wz_rps;
} oamr_swerve4_twist_t;

typedef struct {
    float angle_rad;
    float speed_mps; /* may be negative after the 180 degree flip */
} oamr_swerve4_module_state_t;

/* Module positions finite and pairwise distinct, not all on one point. */
bool oamr_swerve4_geometry_valid(const oamr_swerve4_geometry_t *geometry);

/*
 * Inverse kinematics. For each module v = (vx - wz * y, vy + wz * x).
 * Speeds are normalised: if any |speed| > max_wheel_mps every speed is scaled
 * by the same factor (keeps the motion direction and the centre of rotation).
 * For a module with zero speed the angle is kept from previous (may be NULL:
 * then 0). *scaled (may be NULL) tells whether normalisation hit.
 */
oamr_status_t oamr_swerve4_inverse(const oamr_swerve4_geometry_t *geometry,
                                   const oamr_swerve4_twist_t *twist,
                                   const oamr_swerve4_module_state_t *previous,
                                   oamr_swerve4_module_state_t out[OAMR_SWERVE4_MODULES],
                                   bool *scaled);

/*
 * Module angle optimisation: if the target angle is more than 90 degrees from
 * the current angle, steer to target + 180 degrees and reverse the speed.
 * The result angle is within 90 degrees of current.
 */
oamr_swerve4_module_state_t oamr_swerve4_optimise(oamr_swerve4_module_state_t target,
                                                  float current_angle_rad);

/* Forward kinematics: least-squares twist from four measured module states. */
oamr_status_t oamr_swerve4_forward(const oamr_swerve4_geometry_t *geometry,
                                   const oamr_swerve4_module_state_t in[OAMR_SWERVE4_MODULES],
                                   oamr_swerve4_twist_t *twist);

float oamr_swerve4_wrap_angle(float angle_rad);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_SWERVE4_H */

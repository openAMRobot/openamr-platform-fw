/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DIFF_ODOMETRY_H
#define OAMR_DIFF_ODOMETRY_H

#include "oamr/diff_drive.h"
#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Odometry from per-wheel position counters (ZLAC 6064h:01/02, I32 counts).
 *
 * Counter deltas use modular 32-bit arithmetic, so a counter that wraps from
 * INT32_MAX to INT32_MIN gives the right small delta. A delta larger than
 * max_delta_counts in one update is rejected as a jump (drive reset, wrong
 * frame, lost samples), the sample becomes the new reference and the pose is
 * not changed; the rejection is counted. The first sample after init or after
 * a reset only sets the reference.
 *
 * Counts are robot-forward positive: the backend applies the per-wheel sign
 * (one place for that fact, see oamr/drive_backend.h). Counts per wheel
 * revolution is a parameter with no default: TODO(Evans) from the wheels-up
 * bench (the drive's count resolution for 6064h is not recorded).
 *
 * Integration: exact arc (second-order midpoint for small turns). Pose in the
 * odom frame: x, y in metres, yaw in rad wrapped to (-pi, pi].
 */
typedef struct {
    oamr_diff_geometry_t geometry;
    float counts_per_rev;      /* > 0 */
    uint32_t max_delta_counts; /* > 0 */
} oamr_odometry_config_t;

typedef struct {
    double x_m;
    double y_m;
    double yaw_rad;
    double distance_m; /* accumulated path length of the base centre */
} oamr_pose2d_t;

typedef struct {
    oamr_odometry_config_t config;
    bool configured;
    bool have_reference;
    int32_t last_left;
    int32_t last_right;
    oamr_pose2d_t pose;
    uint32_t updates;
    uint32_t jumps_rejected;
    uint32_t invalid_inputs;
} oamr_odometry_t;

bool oamr_odometry_config_valid(const oamr_odometry_config_t *config);

/* Returns INVALID (and stays unconfigured) for a bad configuration. */
oamr_status_t oamr_odometry_init(oamr_odometry_t *odometry, const oamr_odometry_config_t *config);

/* Forget the counter reference (after a drive restart or a bus loss). The
 * pose is kept. */
void oamr_odometry_reset_reference(oamr_odometry_t *odometry);

/* Feed one pair of counters that were sampled together (one TPDO frame, or
 * two samples the caller accepts as simultaneous). Returns OK when the pose
 * advanced or only the reference was set, STALE never, ERROR on a rejected
 * jump, INVALID when unconfigured. *delta (may be NULL) receives the body
 * motion of this step. */
oamr_status_t oamr_odometry_update(oamr_odometry_t *odometry, int32_t left_counts,
                                   int32_t right_counts, oamr_twist_t *delta);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DIFF_ODOMETRY_H */

/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DRIVE_CONTROL_H
#define OAMR_DRIVE_CONTROL_H

/*
 * Drive control tick: command -> limits -> wheel targets -> backend, plus
 * odometry and the drive part of the I8 base status.
 *
 * Talks to exactly one backend through oamr/drive_backend.h and to lane H
 * through oamr/drive_safety_hooks.h. It never includes a concrete backend
 * header. It decides nothing about safety: wheel targets are passed to the
 * backend only when the permit provider says GRANTED in this tick, the
 * command is fresh by the provider's command_fresh(), and no inhibit bit is
 * set. In every other case the backend receives zero targets.
 *
 * SAFETY STUB: no permit provider on main. The drive stays disabled until an
 * approved safety PR supplies one.
 */

#include "oamr/diff_drive.h"
#include "oamr/diff_odometry.h"
#include "oamr/drive_backend.h"
#include "oamr/drive_safety_hooks.h"
#include "oamr/motion_limits.h"
#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    oamr_drive_profile_t configured_profile; /* from the robot configuration */
    oamr_diff_geometry_t geometry;
    oamr_motion_limits_t limits;
    oamr_odometry_config_t odometry; /* geometry inside must equal geometry */
} oamr_drive_control_config_t;

/* Which value differs when the drive is inhibited for PROFILE or CONFIG. */
typedef enum {
    OAMR_DRIVE_MISMATCH_NONE = 0,
    OAMR_DRIVE_MISMATCH_PROFILE,         /* configured_profile != build profile */
    OAMR_DRIVE_MISMATCH_BACKEND_PROFILE, /* backend ops profile != build profile */
    OAMR_DRIVE_MISMATCH_GEOMETRY,        /* geometry invalid */
    OAMR_DRIVE_MISMATCH_LIMITS,          /* limits invalid or above the ceiling */
    OAMR_DRIVE_MISMATCH_ODOMETRY,        /* odometry config invalid or other geometry */
    OAMR_DRIVE_MISMATCH_BACKEND_CONFIG   /* backend init rejected its config */
} oamr_drive_mismatch_t;

typedef enum {
    OAMR_DRIVE_STATE_DISABLED = 0, /* zero targets sent this tick */
    OAMR_DRIVE_STATE_TARGETS_PASSED /* the tick's targets were passed on */
} oamr_drive_state_t;

/* Drive part of the I8 base status. */
typedef struct {
    oamr_drive_profile_t build_profile;
    oamr_drive_profile_t configured_profile;
    oamr_drive_mismatch_t mismatch;
    oamr_drive_state_t state;
    uint32_t inhibit;              /* OAMR_DRIVE_INHIBIT_* of the last tick */
    oamr_drive_permit_t permit;    /* last answer; DENIED when not asked */
    oamr_drive_backend_state_t backend;
    oamr_twist_t command;          /* last accepted command */
    uint64_t command_us;           /* 0 = none */
    oamr_twist_t limited;          /* status ramp: the command after ceiling and rate
                                      limiter as if the drive had been enabled all along;
                                      zero while command_fresh() says stale; with no
                                      hooks it follows the last command (status only) */
    oamr_wheel_speeds_t computed;  /* wheel targets of the status ramp */
    oamr_wheel_speeds_t sent;      /* what went to the backend (zero if disabled) */
    bool measured_valid;
    oamr_twist_t measured;         /* from both wheels' feedback */
    oamr_pose2d_t pose;
    bool odometry_valid;
    uint64_t odometry_sample_us; /* capture time of the position pair */
    uint32_t ticks;
    uint32_t disabled_ticks;
    uint32_t commands_rejected;    /* non-finite or out-of-order stamps */
    uint32_t clamped;              /* ceiling hits */
    uint32_t wheel_scaled;         /* rim ceiling hits */
    uint32_t permit_overridden;    /* GRANTED while inhibit != 0 */
    uint32_t faults_reported;
    uint32_t odometry_jumps;
} oamr_drive_status_t;

typedef struct {
    oamr_drive_profile_t build_profile;
    oamr_drive_control_config_t config;
    oamr_drive_backend_t backend;
    const oamr_drive_safety_hooks_t *hooks;
    bool initialised;
    uint32_t config_inhibit;
    oamr_drive_mismatch_t mismatch;
    bool have_command;
    oamr_twist_t command;
    uint64_t command_us;
    oamr_twist_t previous; /* rate limiter memory of what was sent (zero while disabled) */
    oamr_twist_t shadow;   /* rate limiter memory for the status only */
    bool have_tick;
    uint64_t last_tick_us;
    bool requested_enabled;
    uint32_t last_counts_seq;
    oamr_odometry_t odometry;
    oamr_drive_status_t status;
} oamr_drive_control_t;

/*
 * build_profile is the compile-time profile (OAMR_DRIVE_BUILD_PROFILE on the
 * board). hooks may be NULL (PR 1): permit is never asked, targets stay zero.
 * A config or profile problem does not fail init: the control runs, reports,
 * and stays inhibited. Returns INVALID only for NULL control or backend ops.
 */
oamr_status_t oamr_drive_control_init(oamr_drive_control_t *control,
                                      oamr_drive_profile_t build_profile,
                                      const oamr_drive_control_config_t *config,
                                      oamr_drive_backend_t backend,
                                      const void *backend_config,
                                      const oamr_drive_safety_hooks_t *hooks, uint64_t now_us);

/* Accept a body twist stamped with its receipt time. Rejects (INVALID)
 * non-finite values and a stamp of 0; STALE for a stamp older than the last
 * accepted one (out of order), which is dropped. */
oamr_status_t oamr_drive_control_set_command(oamr_drive_control_t *control,
                                             const oamr_twist_t *command, uint64_t stamp_us);

/* One control tick. */
/* Recheck the live backend and safety hooks before releasing a deferred target. */
bool oamr_drive_control_target_allowed(const oamr_drive_control_t *control, uint64_t now_us);
void oamr_drive_control_invalidate_command(oamr_drive_control_t *control);
void oamr_drive_control_clear_command(oamr_drive_control_t *control);

oamr_status_t oamr_drive_control_tick(oamr_drive_control_t *control, uint64_t now_us);

const oamr_drive_status_t *oamr_drive_control_status(const oamr_drive_control_t *control);

const char *oamr_drive_mismatch_name(oamr_drive_mismatch_t mismatch);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DRIVE_CONTROL_H */

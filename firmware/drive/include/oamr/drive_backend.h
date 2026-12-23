/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DRIVE_BACKEND_H
#define OAMR_DRIVE_BACKEND_H

/*
 * One drive backend interface, selected at build time (build profile).
 *
 * The core (firmware/drive_core) sees only this header and
 * drive_safety_hooks.h. It never includes a concrete backend header; the
 * host test drive_core_include_guard fails if it does.
 *
 * Profiles:
 *   zltech_canopen  Option A, ZLAC8015D on CANopen (implemented)
 *   zd_pwm_encoder  Option B, two ZBLD drivers with PWM speed and FWD/REV
 *                   inputs, AS5040 quadrature feedback (firmware/drive/
 *                   zd_pwm_encoder); outputs disabled until the owner's
 *                   enable boundary
 *   swerve4         cycle 3 slot (four steerable modules); interface only, in
 *                   no board image (see firmware/kinematics/swerve4)
 */

#include "oamr/diff_drive.h"
#include "oamr/drive_safety_hooks.h"
#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OAMR_DRIVE_PROFILE_INVALID = 0,
    OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN = 1,
    OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER = 2,
    OAMR_DRIVE_PROFILE_SWERVE4 = 3
} oamr_drive_profile_t;

/* "zltech_canopen", "zd_pwm_encoder", "swerve4", "invalid". */
const char *oamr_drive_profile_name(oamr_drive_profile_t profile);

/* Boot read-back summary, drive-neutral. */
typedef enum {
    OAMR_DRIVE_READBACK_NOT_STARTED = 0,
    OAMR_DRIVE_READBACK_RUNNING,
    OAMR_DRIVE_READBACK_MATCH,    /* every compared entry MATCH, nothing pending */
    OAMR_DRIVE_READBACK_MISMATCH, /* a compared entry differs */
    OAMR_DRIVE_READBACK_PENDING,  /* all compared entries match, ruling entries open */
    OAMR_DRIVE_READBACK_UNVERIFIED /* a read failed (timeout, abort, protocol) */
} oamr_drive_readback_state_t;

typedef struct {
    bool valid;      /* fresh and plausible feedback for this wheel */
    float rad_s;     /* measured wheel speed, robot-forward positive */
    uint64_t age_us; /* now - sample time; UINT64_MAX if never */
} oamr_drive_wheel_feedback_t;

/* Backend state snapshot, filled by read_state(). */
typedef struct {
    oamr_drive_profile_t profile;
    uint32_t inhibit; /* OAMR_DRIVE_INHIBIT_* bits the backend sees */
    oamr_drive_readback_state_t readback;
    uint16_t readback_first_index; /* first object not MATCH; 0 if none */
    uint8_t readback_first_subindex;
    uint8_t readback_first_result; /* backend-specific result code of that entry */
    bool heartbeat_alive;
    uint8_t heartbeat_class;   /* backend-specific class code, 0 = not configured */
    uint64_t heartbeat_age_us; /* UINT64_MAX if never */
    uint8_t nmt_state;         /* 0xFF = none seen */
    bool statusword_valid;
    uint16_t statusword;
    uint8_t cia402_state;
    bool bus_off;
    bool bus_start_failed;
    bool bus_error_passive;
    bool bus_tx_failed;
    uint32_t drive_fault_code; /* vendor fault code word, 0 = none or unknown */
    bool emcy_active;
    uint16_t last_emcy_code;
    oamr_drive_wheel_feedback_t left;
    oamr_drive_wheel_feedback_t right;
    uint32_t frames_sent;
    uint32_t tx_failures;
    uint32_t rx_rejected; /* malformed, wrong length, out of order */
    /* Appended (independent firmware audit, 19 Dec spot-check, finding H2): the evidence that a state change is the answer to a command. */
    uint64_t statusword_us;      /* the time the board's receive path stamped on the frame that carried statusword (0 = none); valid with statusword_valid */
    uint32_t session_generation; /* changes whenever the drive's session starts again (a boot-up message): an observation of one session says nothing about another */
} oamr_drive_backend_state_t;

/* Position counters sampled together, robot-forward positive: the backend
 * applies each wheel's mounting sign (wrapping negation). */
typedef struct {
    bool valid;
    uint32_t seq; /* increments on each new pair; 0 = none */
    int32_t left;
    int32_t right;
    uint64_t sample_us;
} oamr_drive_counts_t;

typedef struct {
    oamr_drive_profile_t profile;
    const char *name;
    /* Backend-specific config, typed by the backend. Returns INVALID for a
     * bad config; the backend then stays inhibited (CONFIG). */
    oamr_status_t (*init)(void *ctx, const void *config, uint64_t now_us);
    /* Start or restart the configuration check (boot read-back). */
    oamr_status_t (*configure)(void *ctx, uint64_t now_us);
    /* Process inputs and timers. Called once per control tick before
     * read_state(). */
    oamr_status_t (*poll)(void *ctx, uint64_t now_us);
    /* Send the wheel targets of this tick. The backend sends zero for both
     * wheels when its own inhibit is non-zero, whatever it is given. */
    oamr_status_t (*set_wheel_velocities)(void *ctx, const oamr_wheel_speeds_t *wheels,
                                          uint64_t now_us);
    oamr_status_t (*read_state)(void *ctx, uint64_t now_us, oamr_drive_backend_state_t *state);
    oamr_status_t (*read_odometry_counts)(void *ctx, oamr_drive_counts_t *counts);
    /* Next fault event, edge triggered. false when none. */
    bool (*pop_fault)(void *ctx, oamr_drive_fault_report_t *report);
} oamr_drive_backend_ops_t;

typedef struct {
    const oamr_drive_backend_ops_t *ops;
    void *ctx;
} oamr_drive_backend_t;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DRIVE_BACKEND_H */

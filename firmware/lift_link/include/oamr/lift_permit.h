/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_PERMIT_H
#define OAMR_LIFT_PERMIT_H
/*
 * The lift permit and the motion interlock of the base controller, from the evidence the board hands in once per main-loop pass. LANE H:
 * needs two human approvals, one of them Evans; nothing is powered with it before approval.
 *
 * The permit is granted only when ALL hold (Evans, 15 and 17 Dec; platform-fw #20, I8 Lift Permit design v0):
 *   - the base is stopped, by the ONE base_stopped rule of the firmware (firmware/base_status, board_base_stopped(): both wheels below one
 *     setting for one hold time, from valid ZLAC feedback; E-01 rev 5: 1 rpm, 500 ms, provisional pending B5; Evans, 18 Dec, decision 5).
 *     This module has no wheel rule of its own: the board hands in the result as a stop evidence; unknown or invalid feedback is "not stopped";
 *   - fresh, current-session ArmStatus says both arms (and the combined pose) are STOWED, with no active trajectory, jog, motion or
 *     stopping, and healthy controllers (OD-6: STOWED only, CARRY is future work);
 *   - the base controller's health is OK and there is no blocking fault;
 *   - the CTL-017 link is alive.
 * It is withdrawn at once on any loss (the next evaluation, and the link sends a frame at once). After boot or reset it is denied
 * until a fresh complete evidence set has been seen: nothing survives a boot. When the evidence is complete again the flag is granted
 * again by the same rule (tools/spec/model.py has no latch, and the vectors permit_base_06 and permit_ctl_03 show it); no lift
 * command is ever replayed, because this firmware never sends one (lift_link.h).
 *
 * ArmStatus is the placeholder schema below (the schema is not agreed with manipulation: every field and every encoding is a
 * TODO(Evans) setting). It reaches the firmware as a plain struct in RAM, written by the micro-ROS adapter (step 2.4) or, until then, by
 * a debugger or a test through the ELF symbol: the same pattern as the host interface of oamr/host_if.h. Freshness is the LOCAL time at which
 * the firmware sees update_counter change; no ROS or header timestamp is ever used. A counter value that is already there at start is
 * stale RAM, not a message.
 *
 * Pure C11, no HAL, no clock calls: time is passed in.
 */
#include "oamr/base_permit.h"
#include "oamr/lift_link.h"
#include "oamr/motion_interlock.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- ArmStatus, placeholder schema (TODO(Evans): agree with manipulation) ------------------------------------------------------------ */

#define OAMR_ARM_MOTION_IDLE 0u  /* motion_state: IDLE. Any other value (trajectory, jog, motion, stopping, unknown) is "not idle" */
#define OAMR_ARM_HEALTH_OK 0u    /* health: OK. Any other value is "not healthy" */
#define OAMR_ARM_REPORT_VALID 1u /* validity: the controller marks the report valid. Any other value is invalid */

typedef struct {
    uint32_t identity;     /* which arm controller: carried and shown, not used in a decision (placeholder) */
    uint32_t session;      /* the boot or session of the sender; must equal session_current */
    uint32_t sequence;     /* per arm; must advance (wrap-safe) between two accepted reports */
    uint32_t pose_class;   /* the values of oamr_pose_t: 0 UNKNOWN, 1 STOWED, 2 CARRY, 3 OTHER; only STOWED is permitted */
    uint32_t motion_state; /* OAMR_ARM_MOTION_IDLE or active */
    uint32_t health;       /* OAMR_ARM_HEALTH_OK or not */
    uint32_t validity;     /* OAMR_ARM_REPORT_VALID or not */
} oamr_arm_report_t;

typedef struct {
    uint32_t session_current; /* the session the adapter has established with the manipulation side; 0 = none: everything is rejected */
    oamr_arm_report_t left;
    oamr_arm_report_t right;
    uint32_t bimanual_pose; /* the combined pose class (the vectors carry one); only STOWED is permitted */
    uint32_t update_counter; /* written LAST by the adapter: a change is one new ArmStatus message */
} oamr_arm_status_if_t;

/* ---- evidence ------------------------------------------------------------------------------------------------------------------------ */

typedef struct {
    uint64_t now_us;
    oamr_base_stop_evidence_t base_stop; /* the shared base_stopped rule, see oamr_lift_stop_evidence() */
    const oamr_arm_status_if_t *arms; /* a consistent snapshot (NULL = none yet) */
    bool base_health_ok;              /* the base controller's own health (loop checks, sensing) */
    bool blocking_fault;              /* a fault that blocks the permit (drive fault, safety chain not confirmed closed) */
    bool link_alive;                  /* oamr_lift_link_alive() */
} oamr_lift_inputs_t;

typedef struct {
    oamr_base_permit_cfg_t permit;
    uint32_t unknown_hold_us; /* a denied permit is reported UNKNOWN for this long after start; a report only. TODO(Evans) */
    bool bench_no_arms;       /* the bench profile "no arms fitted": skips the ArmStatus check of the MOTION INTERLOCK only */
} oamr_lift_permit_cfg_t;

typedef struct {
    oamr_lift_permit_cfg_t cfg;
    oamr_base_permit_t core;
    oamr_motion_interlock_t interlock;
    uint64_t start_us;
    bool started;
    uint32_t arm_msg_seq;
    uint32_t arm_session;
    bool counter_seen;
    uint32_t last_counter;
    bool have_seq_l;
    bool have_seq_r;
    uint32_t last_seq_l;
    uint32_t last_seq_r;
    /* results of the last update */
    bool permit;
    bool base_stopped;
    oamr_permit_reason_t reason;
    oamr_lift_reason_t wire_reason;
    oamr_interlock_decision_t interlock_state; /* what a wheel command would get now (no counting) */
    /* counters */
    uint32_t updates;
    uint32_t arm_messages;
    uint32_t arm_rejected;
    uint32_t session_changes;
} oamr_lift_permit_t;

/*
 * The stop evidence from the three facts that the board takes from the shared base_stopped rule: the wheel feedback is valid (and fresh: the drive
 * backend refuses a stale sample), both wheels are below the limit now, and the rule says stopped (the hold time is complete).
 */
oamr_base_stop_evidence_t oamr_lift_stop_evidence(bool feedback_valid, bool wheels_below, bool stopped);

/*
 * What /base/aux_status reports of the permit (lift_permit, lift_permit_reason_code, lift_permit_max_age_ms), from the last update:
 *   known         false while the permit is UNKNOWN: the first unknown_hold after start, or not configured (OBS_UNKNOWN); true gives YES / NO by permit
 *   permit        the flag that the frames carry now
 *   reason_code   the wire reason of the permit frame (the I8 table: 0 NONE, 1 UNKNOWN, 2 BASE_MOVING ...), the same byte as the frame's
 *   max_age_ms    how long after its receipt a consumer may treat this report as current; never 0 (the contract calls 0 invalid):
 *                 permit_stale_ms (CTL-017's own stale time, contract section 4.4: after that long without a new frame CTL-017 treats the
 *                 permit as gone) plus one publication period of the message (a report is up to one period old when it is built).
 */
typedef struct {
    bool known;
    bool permit;
    uint16_t reason_code;
    uint32_t max_age_ms;
} oamr_lift_aux_t;

void oamr_lift_permit_aux(const oamr_lift_permit_t *p, uint32_t permit_stale_ms, uint32_t aux_period_ms, oamr_lift_aux_t *out);

void oamr_lift_permit_init(oamr_lift_permit_t *p, const oamr_lift_permit_cfg_t *cfg, uint64_t now_us);

/* Once per main-loop pass: take the evidence, evaluate, set the results above. */
void oamr_lift_permit_update(oamr_lift_permit_t *p, const oamr_lift_inputs_t *in);

/* A wheel command is about to be passed on: the interlock decision (counted). true = pass it on, false = reject it. */
bool oamr_lift_permit_wheel_command_allowed(oamr_lift_permit_t *p, uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif /* OAMR_LIFT_PERMIT_H */

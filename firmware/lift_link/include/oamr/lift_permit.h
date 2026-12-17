/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_PERMIT_H
#define OAMR_LIFT_PERMIT_H
/*
 * The lift permit and the motion interlock of the base controller, from the evidence the board hands in once per main-loop pass. LANE H:
 * needs two human approvals, one of them Evans; nothing is powered with it before approval.
 *
 * The permit is granted only when ALL hold (Evans, 15 and 17 Dec; platform-fw #20, I8 Lift Permit design v0):
 *   - the base is stopped: both wheels below the limit continuously for the hold time (E-01 rev 5: 1 rpm, 500 ms; settings, provisional
 *     pending B5), from FRESH, VALID ZLAC feedback: invalid or stale feedback is "not stopped";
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
    bool valid;      /* fresh and plausible feedback of this wheel (oamr_drive_wheel_feedback_t.valid) */
    float speed;     /* the unit of the limits in the configuration (the board uses rad/s) */
    uint64_t age_us; /* now minus the time the sample arrived (oamr_drive_wheel_feedback_t.age_us) */
} oamr_lift_wheel_t;

typedef struct {
    uint64_t now_us;
    oamr_lift_wheel_t left;
    oamr_lift_wheel_t right;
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
    uint32_t wheel_seq;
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
 * The boot identity: a 32-bit mix (FNV-1a over four words) of the device's unique identity and a boot-specific word. The frame carries its
 * low 16 bits, never 0. PROVISIONAL: the source of the I8 boot_id is not defined in this repository (TODO(Evans)); with a boot-specific word that
 * does not change from one boot to the next the identity is constant per device (docs/safety/h723-lift-permit.md, open question 1).
 */
uint32_t oamr_lift_boot_id_mix(uint32_t uid0, uint32_t uid1, uint32_t uid2, uint32_t boot_word);

#define OAMR_LIFT_WHEEL_SESSION 1u /* the wheel evidence is local: one session for the whole boot */

void oamr_lift_permit_init(oamr_lift_permit_t *p, const oamr_lift_permit_cfg_t *cfg, uint64_t now_us);

/* Once per main-loop pass: take the evidence, evaluate, set the results above. */
void oamr_lift_permit_update(oamr_lift_permit_t *p, const oamr_lift_inputs_t *in);

/* A wheel command is about to be passed on: the interlock decision (counted). true = pass it on, false = reject it. */
bool oamr_lift_permit_wheel_command_allowed(oamr_lift_permit_t *p, uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif /* OAMR_LIFT_PERMIT_H */

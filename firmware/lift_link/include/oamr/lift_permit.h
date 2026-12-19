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
 * the firmware sees the generation (update_counter) change to a new even value; no ROS or header timestamp is ever used. A counter value that is already there at start is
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
    uint32_t update_counter; /* the GENERATION of the snapshot (a seqlock): ODD while the producer is writing, EVEN when the snapshot is complete; see below */
} oamr_arm_status_if_t;

_Static_assert(sizeof(oamr_arm_status_if_t) == 17u * sizeof(uint32_t), "ArmStatus host interface: 17 words, the generation last");

/*
 * Publication protocol of the snapshot (independent firmware audit, 18 Dec, finding H8). The 17 words are shared with a producer that is not synchronised with
 * the main loop (the micro-ROS adapter, a debugger, a test), so no word-by-word copy of them is coherent by itself. The protocol is an odd/even generation:
 *   producer:  generation += 1 (odd, "writing"); fence; write the 16 payload words; fence; generation += 1 (even, "complete");
 *   consumer:  g1 = generation; if g1 is odd, retry; fence; copy the 16 payload words; fence; g2 = generation; accept the copy only if g2 == g1.
 * Only a copy that was taken between two reads of the SAME EVEN generation is one complete message, and only such a copy can refresh the evidence; a producer
 * that is paused between two words leaves the generation odd and nothing is accepted from it. A new message is a new even generation (the old value of the
 * counter was a plain +1 per message, and the first version of the protocol had no odd state: a producer written for it must be changed). A generation that
 * is odd at start-up is a write in progress or stale RAM: it is ignored until an even one appears; an even one that is already there at start is stale RAM
 * and not a message (the first even value seen is only remembered).
 * The words are reached through a load / store function so that the host tests can pause a writer at every word boundary (the board's functions read and
 * write the volatile symbol arm_status_if).
 */
#define OAMR_ARM_STATUS_WORDS 17u
#define OAMR_ARM_COUNTER_INDEX 16u

typedef uint32_t (*oamr_arm_load_fn)(void *ctx, unsigned index);
typedef void (*oamr_arm_store_fn)(void *ctx, unsigned index, uint32_t value);

/* Consumer: true and a complete snapshot in *out (with its even generation in update_counter), or false after max_tries attempts (a write in progress or
 * unstable). After a failed read *out must not be used. */
bool oamr_arm_status_read(oamr_arm_load_fn load, void *ctx, oamr_arm_status_if_t *out, unsigned max_tries);

/* Producer: publishes msg (its update_counter is ignored) as the next generation. *generation is the producer's own even generation, advanced by 2. */
void oamr_arm_status_publish(oamr_arm_store_fn store, void *ctx, const oamr_arm_status_if_t *msg, uint32_t *generation);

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
 * What /base/aux_status reports of the permit, from the last update of a RUNNING producer (lift_permit, lift_permit_reason_code, lift_permit_max_age_ms):
 *   permit        the flag that the frames carry now: YES (true) or NO (false). A running producer never reports UNKNOWN: OBS_UNKNOWN with the reason UNKNOWN and an age
 *                 of 0 is only for "no producer" (the lift module is not running: the placeholder of /base/aux_status)
 *   reason_code   the reason byte of the permit frame, widened to the message field: ONE table of 0 to 10 (0 only for a grant, 1 UNKNOWN). While the first
 *                 unknown_hold after start masks the reason of a denial, a denial reports NO with the reason 1; the actual cause stays in the diagnostic record
 *                 (reason_internal of board_lift_record). It reports the producer's DECISION; it is not an acknowledgement from CTL-017 or the lift.
 *   max_age_ms    how long after its receipt a host may treat this REPORT as current; never 0 (0 is invalid in the contract): permit_stale_ms (CTL-017's stale time for
 *                 the frames, contract section 4.4) plus one publication period of the message (a report is up to one period old when it is built). It does not
 *                 extend CTL-017's own 200 ms timeout for the frames, nor the 50 ms period of the frames: the host ages a new, in-sequence observation from its
 *                 local receipt time and applies its own ceiling; an invalid, expired or retained old sample can never grant.
 */
typedef struct {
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

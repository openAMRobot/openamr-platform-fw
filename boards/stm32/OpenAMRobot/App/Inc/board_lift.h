/* SPDX-License-Identifier: MIT */
#ifndef BOARD_LIFT_H
#define BOARD_LIFT_H

#include "oamr/lift_permit.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The lift permit producer, the CTL-017 link on FDCAN3 and the base motion interlock on the board (lane H, Phase 3): the glue between the
 * portable modules (firmware/safety, firmware/lift_link) and what the board has: the ZLAC wheel feedback, the Y32 state, the drive fault, the
 * loop's own health, FDCAN3 and the clock. Needs two human approvals, one of them Evans; nothing is powered with it before approval. The design,
 * the reason table and the frame are in docs/safety/h723-lift-permit.md.
 *
 * The ArmStatus host interface is the plain struct arm_status_if (oamr_arm_status_if_t, firmware/lift_link/include/oamr/lift_permit.h): it is
 * written from outside (the micro-ROS adapter of step 2.4, a debugger, a Renode test through the ELF symbol) with the odd / even generation protocol of
 * oamr/lift_permit.h (update_counter is odd while the producer writes and even when the snapshot is complete).
 *
 * board_lift_record is the record of the module, readable by symbol: the settings in use, the state and the counters. All fields are 32 bit, in
 * this order (the Renode tests read them by offset).
 */
#define BOARD_LIFT_RECORD_MAGIC UINT32_C(0x4C494654) /* "LIFT" */
/* The version changes whenever a field is added, removed or changes meaning, so that a tool that reads the record by offset can refuse a layout it does not know.
 *   1  the layout of integration step 2 (216 bytes); the word at byte 200 was aux_known (1 = the permit is YES or NO, 0 = UNKNOWN) in the first commits of #99
 *   2  aux_known became aux_permit (OBS_YES 2 or OBS_NO 1: the report of a running producer is never UNKNOWN, independent firmware audit, 19 Dec spot-check, B12), and the
 *      words permit_withdraw_transmitted ... tx_unknown_completions and blocking_mask were appended (256 bytes) */
#define BOARD_LIFT_RECORD_VERSION UINT32_C(2)

typedef struct {
  uint32_t magic;
  uint32_t version;
  /* the settings in use */
  uint32_t node_id;
  uint32_t permit_cob_id;
  uint32_t permit_period_ms;
  uint32_t permit_stale_ms; /* CTL-017's setting: recorded, not enforced here */
  uint32_t hb_consumer_ms;
  uint32_t hb_producer_ms;
  uint32_t status_timeout_ms;
  uint32_t arm_stale_ms;
  uint32_t unknown_hold_ms;
  uint32_t bench_no_arms; /* 1: the bench profile "no arms fitted" is built in (the motion interlock skips its ArmStatus check) */
  uint32_t deploy_profile;
  uint32_t boot_id; /* 32 bit; the permit frame carries the low 16 bits */
  /* the state */
  uint32_t permit;          /* the flag the frames carry now */
  uint32_t reason_wire;     /* oamr_lift_reason_t */
  uint32_t reason_internal; /* oamr_permit_reason_t */
  uint32_t base_stopped;    /* the stop evidence says STOPPED: the shared rule board_base_stopped() */
  uint32_t stop_evidence;   /* oamr_base_stop_evidence_t handed to the permit this pass: 0 UNKNOWN, 1 MOVING, 2 NOT_QUALIFIED, 3 STOPPED */
  uint32_t link_alive;
  uint32_t link_class;     /* oamr_co_hb_class_t of the CTL-017 heartbeat */
  uint32_t node_nmt_state; /* last heartbeat state of CTL-017 (0xFF none) */
  uint32_t interlock;      /* oamr_interlock_decision_t a wheel command would get now */
  uint32_t interlock_checks;
  uint32_t interlock_allowed;
  uint32_t interlock_denied;
  uint32_t interlock_bench_skips;
  /* the link */
  uint32_t permit_seq; /* the sequence of the last frame sent */
  uint32_t permit_frames;
  uint32_t permit_withdraw_frames;
  uint32_t permit_tx_failed;
  uint32_t hb_frames_rx;
  uint32_t nmt_starts;
  uint32_t tpdo1_frames;
  uint32_t tpdo1_in_sync;
  uint32_t tpdo1_gaps;
  uint32_t tpdo1_losses;
  uint32_t last_cmd_result; /* 0xFF: none since start-up */
  uint32_t emcy_frames;
  uint32_t grants;
  uint32_t withdrawals;
  /* the evidence */
  uint32_t arm_messages;
  uint32_t arm_rejected;
  uint32_t session_changes;
  uint32_t wheel_left_valid;
  uint32_t wheel_right_valid;
  uint32_t blocking_fault; /* 1: something blocks the permit (blocking_mask is non-zero): the set is oamr/lift_blocking.h */
  uint32_t can_started;
  uint32_t init_fault; /* 0 none, 1 the link configuration was refused, 2 FDCAN3 did not start */
  uint32_t polls;
  uint32_t aux_permit;      /* what /base/aux_status last took from board_lift_aux(): OBS_YES (2) or OBS_NO (1); 0 until the first pass */
  uint32_t aux_reason_code;
  uint32_t aux_max_age_ms;
  uint32_t arm_unstable_reads; /* passes in which the ArmStatus snapshot could not be read as one complete generation (a write in progress, or it changed during the copy) */
  /* the delivery of the permit frames (finding H3 of the independent firmware audit, 19 Dec spot-check): acceptance is told from transmission */
  uint32_t permit_withdraw_transmitted; /* accepted denies whose transmission the controller reported: the DELIVERED withdrawals (not an acknowledgement from CTL-017) */
  uint32_t permit_withdraw_lost;        /* accepted denies that were cancelled, flushed or no longer known: sent again */
  uint32_t permit_grants_withheld;      /* passes in which a permit frame was due and withheld until the deny of a withdrawal was known to be transmitted */
  uint32_t deny_inflight;               /* 1: a deny was accepted and its transmission is not known yet */
  uint32_t tx_grants_cancelled;         /* grants that were superseded and never went out */
  uint32_t tx_cancel_lost_race;         /* a cancel was requested and the frame was transmitted all the same */
  uint32_t tx_refused_reserved;         /* heartbeat, NMT or a grant refused to keep the last FIFO element for a deny */
  uint32_t tx_refused_full;             /* a deny that found no free element */
  uint32_t tx_unknown_completions;      /* an element that finished with neither TXBTO nor TXBCF set */
  uint32_t blocking_mask;               /* OAMR_LIFT_BLOCK_* of this pass (oamr/lift_blocking.h): what blocks the permit, 0 = nothing */
} board_lift_record_t;

_Static_assert(sizeof(board_lift_record_t) == 256U, "the Renode tests read board_lift_record by offset");

extern board_lift_record_t board_lift_record;
extern oamr_arm_status_if_t arm_status_if;

/* After the clock, FDCAN3 and the drive path init: sets the record, starts the lift bus. */
void board_lift_init(void);

/* A clock discontinuity (board_clock_epoch changed): the evidence is forgotten, the permit is denied until fresh evidence. */
void board_lift_clock_reset(uint64_t now_us);

/* Once per main-loop pass, after the drive path poll: frames in, the evidence, the permit, the frames out. health_ok is the loop's own checks. */
void board_lift_poll(uint64_t now_us, bool health_ok);

/*
 * The motion interlock, for the wheel-command path of the drive (part B): true = the wheel command may be passed on, false = reject it. The
 * decision is counted. It reads only the ArmStatus evidence; with the bench profile it allows without looking at it (and counts the skip).
 */
bool board_lift_wheel_command_allowed(uint64_t now_us);

/*
 * What /base/aux_status reports of the permit: the flag, the reason byte of the permit frame and a max age that is never 0
 * (oamr_lift_permit_aux, docs/safety/h723-lift-permit.md section 7.2). false while the lift module is not running (the placeholder stays).
 */
bool board_lift_aux(oamr_lift_aux_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_LIFT_H */

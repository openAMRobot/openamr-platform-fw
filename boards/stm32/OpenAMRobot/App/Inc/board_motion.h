/* SPDX-License-Identifier: MIT */
#ifndef BOARD_MOTION_H
#define BOARD_MOTION_H

#include "oamr/base_status.h"
#include "oamr/co_frame.h"
#include "oamr/drive_control.h"
#include "oamr/motion_supervisor.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Step 2.2 part B: the motion path of the base controller. board_motion owns the drive control of #95 (command -> limits -> wheel targets ->
 * backend, odometry), the motion supervisor (the enable and every stop; firmware/motion_safety) and the observer of the host interface
 * (board_host_if). It is called from board_drive.c once per main-loop pass:
 *   board_motion_poll(): the host interface is observed, the supervisor ticks (the stop of a cause is sent in the pass that sees it), the drive control ticks every
 *   OAMR_CONTROL_PERIOD_MS, the record is written.
 *
 * board_motion_record is the state by symbol, one 32-bit word per entry of board_motion_rec_index_t (a 64-bit time is a _LO and a _HI word, a signed
 * quantity is the two's complement of the word); the Renode tests find each offset from this header.
 */
#define BOARD_MOTION_RECORD_MAGIC UINT32_C(0x4D4F5456) /* "MOTV" */
#define BOARD_MOTION_RECORD_VERSION UINT32_C(1)

typedef enum {
  BOARD_MOTION_REC_MAGIC = 0,
  BOARD_MOTION_REC_VERSION = 1,
  BOARD_MOTION_REC_SUP_STATE = 2,        /* oamr_motion_state_t: 0 disabled, 1 enabling, 2 enabled, 3 stopping, 4 disabling */
  BOARD_MOTION_REC_STOP_CAUSE = 3,       /* oamr_stop_cause_t of the last stop (1 = boot) */
  BOARD_MOTION_REC_LAST_REJECT = 4,      /* OAMR_REJECT_* of the last enable request that was refused */
  BOARD_MOTION_REC_ENABLES_ACCEPTED = 5,
  BOARD_MOTION_REC_ENABLES_REJECTED = 6,
  BOARD_MOTION_REC_ENABLES_IGNORED = 7,
  BOARD_MOTION_REC_CONTROLWORDS_SENT = 8,
  BOARD_MOTION_REC_LAST_CW = 9,
  BOARD_MOTION_REC_DISABLES_REPEATED = 10,
  BOARD_MOTION_REC_CW_ACKS = 11,
  BOARD_MOTION_REC_CW_ABORTS = 12,
  BOARD_MOTION_REC_CW_REFUSED = 13,      /* controlwords the guard refused (a value that is not one of the four) */
  BOARD_MOTION_REC_Y32 = 14,             /* 0 unknown, 1 open, 2 closed */
  BOARD_MOTION_REC_HOST_ALIVE = 15,
  BOARD_MOTION_REC_CMD_FRESH = 16,
  BOARD_MOTION_REC_COMMANDS_SEEN = 17,
  BOARD_MOTION_REC_HEARTBEATS_SEEN = 18,
  BOARD_MOTION_REC_ENABLE_REQUESTS_SEEN = 19,
  BOARD_MOTION_REC_STOP_US_LO = 20,      /* local time at which the cause of the last stop was seen */
  BOARD_MOTION_REC_STOP_US_HI = 21,
  BOARD_MOTION_REC_FIRST_FRAME_US_LO = 22, /* local time of the first frame of the stop sequence that the controller accepted */
  BOARD_MOTION_REC_FIRST_FRAME_US_HI = 23,
  BOARD_MOTION_REC_ENABLED_US_LO = 24,
  BOARD_MOTION_REC_ENABLED_US_HI = 25,
  BOARD_MOTION_REC_CONTROL_TICKS = 26,
  BOARD_MOTION_REC_DISABLED_TICKS = 27,
  BOARD_MOTION_REC_INHIBIT = 28,         /* OAMR_DRIVE_INHIBIT_* of the last control tick */
  BOARD_MOTION_REC_PERMIT = 29,
  BOARD_MOTION_REC_CLAMPED = 30,
  BOARD_MOTION_REC_COMMANDS_REJECTED = 31,
  BOARD_MOTION_REC_REQUEST_STATE_CALLS = 32,
  BOARD_MOTION_REC_FAULT_REPORTS = 33,
  BOARD_MOTION_REC_SENT_LEFT_URADS = 34, /* wheel target of the last tick, micro-rad/s, robot-forward positive (signed) */
  BOARD_MOTION_REC_SENT_RIGHT_URADS = 35,
  BOARD_MOTION_REC_MEASURED_V_UMPS = 36, /* measured body speed, micro-m/s (signed) */
  BOARD_MOTION_REC_MEASURED_W_URADPS = 37,
  BOARD_MOTION_REC_ODOM_VALID = 38,
  BOARD_MOTION_REC_POSE_X_UM = 39,       /* odometry pose, micro-metres and micro-radians (signed) */
  BOARD_MOTION_REC_POSE_Y_UM = 40,
  BOARD_MOTION_REC_POSE_YAW_URAD = 41,
  BOARD_MOTION_REC_DISTANCE_UM = 42,
  BOARD_MOTION_REC_ODOM_JUMPS = 43,
  BOARD_MOTION_REC_LEFT_COUNTS = 44,     /* position counters, robot-forward positive (signed) */
  BOARD_MOTION_REC_RIGHT_COUNTS = 45,
  BOARD_MOTION_REC_CONFIG_MISMATCH = 46, /* oamr_drive_mismatch_t of the drive control (0 = none) */
  BOARD_MOTION_REC_STOP_FIRST_CAUSE = 47, /* the first cause since boot */
  BOARD_MOTION_REC_LIMITED_V_UMPS = 48,  /* the command after the ceiling and the rate limiter (status ramp), micro-m/s (signed) */
  BOARD_MOTION_REC_LIMITED_W_URADPS = 49,
  BOARD_MOTION_REC_RPDO_ZERO_SENT = 50,  /* zero-target frames sent by the supervisor itself in a stop */
  BOARD_MOTION_REC_TARGETS_BLOCKED = 51, /* non-zero velocity frames the guard refused */
  BOARD_MOTION_REC_RPDO_HELD = 52,       /* velocity frames not sent because the drive has not been started yet */
  BOARD_MOTION_REC_WORDS = 64
} board_motion_rec_index_t;

extern volatile uint32_t board_motion_record[BOARD_MOTION_REC_WORDS];

/* Builds the drive-control configuration from Config/oamr_drive_config.h, the observer, the supervisor and the hooks, and starts the drive control of #95
 * on the given backend (its init and its boot configuration). Returns the drive control. */
oamr_drive_control_t *board_motion_init(uint64_t now_us, oamr_drive_backend_t backend, const void *backend_config);

/* Once per main-loop pass, after the backend has been fed the frames of the pass. */
void board_motion_poll(uint64_t now_us);

/* What the motion path knows after the last pass, as the inputs of the status messages (base_status.h): supervisor, drive, host, Y32, feedback. */
const oamr_base_obs_t *board_motion_obs(void);

/* An SDO answer for the controlword 6040h belongs to the supervisor, not to the read-back: true when it was consumed. */
bool board_motion_consume_frame(const oamr_co_frame_t *frame);

/* Non-zero velocity targets may go out (the supervisor is enabled or stopping): the guard's question. */
bool board_motion_targets_permitted(void);

/* The velocity frame of the drive control was dropped because the drive is not started (boot configuration). */
void board_motion_note_held_rpdo(void);

/* A frame of the drive path is about to leave on CAN1, a velocity RPDO or a controlword: the guard's counters. */
void board_motion_note_blocked_targets(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_MOTION_H */

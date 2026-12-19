/* SPDX-License-Identifier: MIT */
#ifndef BOARD_BASE_STATUS_H
#define BOARD_BASE_STATUS_H

#include "oamr/base_status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * /base/status (10 Hz) and /base/aux_status (5 Hz), as plain C structs, filled every period from what the firmware observes (board_motion_obs) whether or not a host is
 * connected; the micro-ROS adapter (board_uros.c) publishes the latest one that is pending. boot_id changes on every boot; sequence is +1 per message.
 *
 * board_base_record (symbol, one 32-bit word per entry) is the state by symbol, for the Renode tests and a debugger. base_stopped lives only here: the message has no
 * field for it yet (PROVISIONAL pending B5).
 */
#define BOARD_BASE_RECORD_MAGIC UINT32_C(0x42535452) /* "BSTR" */
#define BOARD_BASE_RECORD_VERSION UINT32_C(1)

typedef enum {
  BOARD_BASE_REC_MAGIC = 0,
  BOARD_BASE_REC_VERSION = 1,
  BOARD_BASE_REC_BOOT_ID = 2,
  BOARD_BASE_REC_STATUS_SEQ = 3,        /* sequence of the last /base/status message filled */
  BOARD_BASE_REC_AUX_SEQ = 4,
  BOARD_BASE_REC_STATUS_FILLS = 5,
  BOARD_BASE_REC_AUX_FILLS = 6,
  BOARD_BASE_REC_STATUS_PUBLISHED = 7,  /* messages the adapter published */
  BOARD_BASE_REC_AUX_PUBLISHED = 8,
  BOARD_BASE_REC_STATE = 9,             /* BaseStatus.state */
  BOARD_BASE_REC_OPERATING_STATE = 10,
  BOARD_BASE_REC_REASON_MASK = 11,
  BOARD_BASE_REC_N_FAULTS = 12,
  BOARD_BASE_REC_FIRST_REASON = 13,
  BOARD_BASE_REC_STOPPED = 14,          /* base_stopped (PROVISIONAL) */
  BOARD_BASE_REC_SAFETY_OK = 15,        /* the Y32 diagnostic, OBS_* */
  BOARD_BASE_REC_LAST_FILL_US_LO = 16,
  BOARD_BASE_REC_LAST_FILL_US_HI = 17,
  BOARD_BASE_REC_LIFT_PERMIT = 18,
  BOARD_BASE_REC_STATUS_PENDING = 19,   /* a message is waiting for the adapter */
  BOARD_BASE_REC_AUX_PENDING = 20,
  BOARD_BASE_REC_STATUS_OVERWRITTEN = 21, /* messages replaced by a newer one before the adapter published them */
  BOARD_BASE_REC_AUX_OVERWRITTEN = 22,
  BOARD_BASE_REC_STATUS_DROPPED = 23,   /* pending messages dropped because the clock of the loop could not be trusted (board_base_status_drop_pending) */
  BOARD_BASE_REC_AUX_DROPPED = 24,
  BOARD_BASE_REC_LIFT_REASON = 25,      /* lift_permit_reason_code of the last /base/aux_status message filled (lane H) */
  BOARD_BASE_REC_LIFT_MAX_AGE = 26,     /* lift_permit_max_age_ms of the same message */
  BOARD_BASE_REC_WORDS = 32
} board_base_rec_index_t;

extern volatile uint32_t board_base_record[BOARD_BASE_REC_WORDS];

/* After the reset cause has been captured and the clock runs. */
void board_base_status_init(uint64_t now_us);

/* Once per main-loop pass, after board_motion_poll. */
void board_base_status_poll(uint64_t now_us);

uint32_t board_base_boot_id(void);

/* The shared base_stopped rule, one step earlier: valid feedback and both wheels below the limit NOW, the hold time not necessarily complete (the lift permit tells
 * BASE_MOVING from BASE_STOP_NOT_QUALIFIED with it). It is the same state as board_base_stopped(), not a second rule. */
bool board_base_stopped_below(void);

const oamr_base_status_t *board_base_status_msg(void);
const oamr_base_aux_t *board_base_aux_msg(void);
bool board_base_status_pending(void);
bool board_base_aux_pending(void);
/* The clock cannot be trusted: a pending message was built before and is not published later (the next one is built from a time that is usable again). Counted. */
void board_base_status_drop_pending(void);
/* The adapter published the pending message. */
void board_base_status_published(void);
void board_base_aux_published(void);

/* base_stopped (PROVISIONAL pending B5). */
bool board_base_stopped(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_BASE_STATUS_H */

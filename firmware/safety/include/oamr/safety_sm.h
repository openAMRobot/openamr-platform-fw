/* SPDX-License-Identifier: MIT */
#ifndef OAMR_SAFETY_SM_H
#define OAMR_SAFETY_SM_H
/*
 * Base controller safety state machine, rev 5 (lane H draft for Evans).
 *
 * LANE H DRAFT. Needs two human approvals, one of them Evans. Not to be
 * flashed on a robot before that. The hardwired E-stop (K1/K2) is outside
 * firmware; nothing here replaces it.
 *
 * This is a table interpreter. The table (safety_sm_table.c) is generated
 * from docs/safety/spec/state_machine.yaml by tools/spec/gen_safety_table.py,
 * one entry per specification row with the row ID, so every transition the
 * firmware makes is a named row of the specification. Semantics follow the
 * specification's tick_semantics exactly:
 *   - events of one step sorted by the priority list (stable),
 *   - applied one after the other, each seeing the result of the previous,
 *   - first matching row in file order fires, exactly one per event,
 *   - outputs read after the last event.
 * Fail-safe on the unknown: an event that is not applicable in the current
 * state, or that matches no row, is a specification error. The state machine
 * then forces the motor output to ZERO, counts the error and keeps the state
 * (it never guesses a transition).
 *
 * Pure C11, no HAL, no globals, no allocation. Deterministic.
 */
#include "oamr/safety_sm_ids.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { OAMR_SM_MOTOR_ZERO = 0, OAMR_SM_MOTOR_FOLLOW = 1 } oamr_sm_motor_t;
typedef enum {
    OAMR_SM_RESULT_NONE = 0,
    OAMR_SM_RESULT_ACCEPTED = 1,
    OAMR_SM_RESULT_REJECTED = 2
} oamr_sm_result_t;

/* Reason templates of the table: reason = base + event parameter. */
#define OAMR_SM_TPL_BOOT 0xF0u          /* BOOT_{cause} */
#define OAMR_SM_TPL_INPUT_INVALID 0xF1u /* INPUT_INVALID:{subcause} */
#define OAMR_SM_TPL_DRIVE 0xF2u         /* DRIVE_{kind} */

/* Event parameter values (index into the parameter list of the specification).
 */
typedef enum { OAMR_SM_CAUSE_POWER_ON = 0, OAMR_SM_CAUSE_WATCHDOG, OAMR_SM_CAUSE_SOFTWARE } oamr_sm_cause_t;
typedef enum {
    OAMR_SM_SUB_MISSING = 0,
    OAMR_SM_SUB_STALE,
    OAMR_SM_SUB_IMPLAUSIBLE,
    OAMR_SM_SUB_RESET_HIGH
} oamr_sm_subcause_t;
typedef enum { OAMR_SM_DRIVE_COMMS = 0, OAMR_SM_DRIVE_CONFIG } oamr_sm_drive_kind_t;

/* Row flags. */
#define OAMR_SM_ROW_RECORD 0x01u
#define OAMR_SM_ROW_RUN_ENTRY 0x02u
#define OAMR_SM_ROW_ACK 0x04u
#define OAMR_SM_ROW_C3_WCM 0x08u /* row Q1: CONFLICT C3 option applies */

typedef struct {
    const char *id;
    uint8_t from;    /* state bit mask */
    uint32_t events; /* event bit mask */
    uint8_t when_session_old;
    uint8_t when_seq_replay;
    uint8_t when_unqueued;
    uint16_t guard_mask;
    uint16_t guard_value;
    uint16_t set_mask; /* latches and variables */
    uint16_t set_value;
    int8_t to;    /* oamr_sm_state_t or -1 (stay) */
    int8_t motor; /* oamr_sm_motor_t or -1 */
    uint8_t reason;
    uint8_t result;
    int8_t then; /* internal follow-up event or -1 */
    uint8_t flags;
} oamr_sm_row_t;

typedef struct {
    oamr_sm_event_t event;
    bool session_old; /* message of an old session (3.1) */
    bool seq_replay;  /* sequence not greater than the last accepted (3.1) */
    bool queued;      /* motion command queued before the latest RUN entry */
    uint8_t param;    /* cause, subcause or kind */
} oamr_sm_event_in_t;

#define OAMR_SM_MAX_EVENTS 16u
#define OAMR_SM_MAX_TICK_REASONS 24u

typedef struct {
    /* Named option, CONFLICT C3 of #50: WCM_FAULT active blocks RUN entry.
     * Default false (rev 5 5.3, owner-confirmed side). */
    bool c3_wcm_blocks_run;
} oamr_sm_config_t;

typedef struct {
    oamr_sm_config_t cfg;
    oamr_sm_state_t state;
    uint16_t cond; /* latches, variables and inputs (OAMR_SM_C_*) */
    oamr_sm_motor_t motor;
    bool booted;
    uint8_t reason_mask[OAMR_SM_R_COUNT]; /* lock episode reasons, in order */
    uint8_t reason_mask_n;
    uint8_t first_reason;
    /* last step */
    uint8_t reasons[OAMR_SM_MAX_TICK_REASONS];
    uint8_t reasons_n;
    uint8_t results[OAMR_SM_MAX_EVENTS * 2u];
    uint8_t results_n;
    /* bookkeeping */
    uint64_t fired; /* row bit mask, coverage evidence */
    uint32_t spec_errors;
    uint8_t visited; /* state bit mask */
} oamr_sm_t;

extern const oamr_sm_row_t oamr_sm_rows[OAMR_SM_ROW_COUNT];
extern const char *const oamr_sm_state_names[OAMR_SM_STATE_COUNT];
extern const char *const oamr_sm_event_names[OAMR_SM_EV_COUNT];
extern const char *const oamr_sm_reason_names[OAMR_SM_R_COUNT];
extern const uint8_t oamr_sm_state_lamp_on[OAMR_SM_STATE_COUNT];
extern const uint8_t oamr_sm_state_charge_request[OAMR_SM_STATE_COUNT];
extern const uint8_t oamr_sm_not_applicable[OAMR_SM_EV_COUNT];
extern const uint8_t oamr_sm_event_rank[OAMR_SM_EV_COUNT];

/* Initial state LOCKED, latches at their boot values, motor ZERO. The first
 * step must carry a boot event (until then the machine stays LOCKED). */
void oamr_sm_init(oamr_sm_t *sm, const oamr_sm_config_t *cfg);
/* Set an input level (OAMR_SM_C_RUN_OK .. OAMR_SM_C_CHARGE_PRE_OK). Levels
 * keep their value until changed; an input never set reads false. */
void oamr_sm_set_input(oamr_sm_t *sm, uint16_t input_bit, bool value);
/* One tick. n > OAMR_SM_MAX_EVENTS is a specification error (nothing applied,
 * motor ZERO). */
void oamr_sm_step(oamr_sm_t *sm, const oamr_sm_event_in_t *events, uint8_t n);
/* Would a fresh, current-session, new-sequence, unqueued motion command
 * received now be executed? Probes a copy; never changes sm. */
bool oamr_sm_motion_admissible(const oamr_sm_t *sm);
bool oamr_sm_lamp_on(const oamr_sm_t *sm);
bool oamr_sm_charge_request(const oamr_sm_t *sm);
const char *oamr_sm_row_id(uint8_t row);

#ifdef __cplusplus
}
#endif
#endif /* OAMR_SAFETY_SM_H */

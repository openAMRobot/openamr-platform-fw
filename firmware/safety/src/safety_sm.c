/* SPDX-License-Identifier: MIT */
/* LANE H DRAFT, needs two human approvals, one of them Evans. See safety_sm.h.
 */
#include "oamr/safety_sm.h"

#include <string.h>

#define BIT(n) (1u << (n))
#define IS_LOCK(s) ((s) == OAMR_SM_LOCKED || (s) == OAMR_SM_CHARGER_FAULT)
#define IS_ACTIVE(s) ((s) == OAMR_SM_RUN || (s) == OAMR_SM_INHIBITED || (s) == OAMR_SM_CHARGING)
#define INPUT_BITS                                                                                           \
    (OAMR_SM_C_RUN_OK | OAMR_SM_C_BASE_STOPPED | OAMR_SM_C_ARMING_OK | OAMR_SM_C_QUALIFIED |                 \
     OAMR_SM_C_CHARGE_PRE_OK)

void oamr_sm_init(oamr_sm_t *sm, const oamr_sm_config_t *cfg)
{
    memset(sm, 0, sizeof(*sm));
    if (cfg != NULL) {
        sm->cfg = *cfg;
    }
    sm->state = OAMR_SM_LOCKED;
    sm->cond = OAMR_SM_C_JETSON_STOP; /* latch boot values: only jetson_stop set */
    sm->motor = OAMR_SM_MOTOR_ZERO;
    sm->visited = (uint8_t)BIT(OAMR_SM_LOCKED);
}

void oamr_sm_set_input(oamr_sm_t *sm, uint16_t input_bit, bool value)
{
    input_bit &= INPUT_BITS; /* latches and variables are not inputs */
    if (value) {
        sm->cond |= input_bit;
    } else {
        sm->cond &= (uint16_t)~input_bit;
    }
}

static uint8_t template_reason(uint8_t reason, uint8_t param)
{
    switch (reason) {
    case OAMR_SM_TPL_BOOT:
        return (param <= OAMR_SM_CAUSE_SOFTWARE) ? (uint8_t)(OAMR_SM_R_BOOT_POWER_ON + param) : 0u;
    case OAMR_SM_TPL_INPUT_INVALID:
        return (param <= OAMR_SM_SUB_RESET_HIGH) ? (uint8_t)(OAMR_SM_R_INPUT_INVALID_MISSING + param) : 0u;
    case OAMR_SM_TPL_DRIVE:
        return (param <= OAMR_SM_DRIVE_CONFIG) ? (uint8_t)(OAMR_SM_R_DRIVE_COMMS + param) : 0u;
    default:
        return reason;
    }
}

static bool row_matches(const oamr_sm_t *sm, const oamr_sm_row_t *r, const oamr_sm_event_in_t *ev)
{
    if ((r->events & BIT(ev->event)) == 0u || (r->from & BIT(sm->state)) == 0u) {
        return false;
    }
    if (r->when_session_old != 0u && !ev->session_old) {
        return false;
    }
    if (r->when_seq_replay != 0u && !ev->seq_replay) {
        return false;
    }
    if (r->when_unqueued != 0u && ev->queued) {
        return false;
    }
    if ((sm->cond & r->guard_mask) != r->guard_value) {
        return false;
    }
    if ((r->flags & OAMR_SM_ROW_C3_WCM) != 0u && sm->cfg.c3_wcm_blocks_run &&
        (sm->cond & OAMR_SM_C_WCM_ACTIVE) != 0u) {
        return false; /* CONFLICT C3 option */
    }
    return true;
}

static void push_reason(oamr_sm_t *sm, uint8_t reason)
{
    if (sm->reasons_n < OAMR_SM_MAX_TICK_REASONS) {
        sm->reasons[sm->reasons_n++] = reason;
    }
}

static void record(oamr_sm_t *sm, uint8_t reason, oamr_sm_state_t prev)
{
    if (IS_ACTIVE(prev) && IS_LOCK(sm->state)) {
        sm->reason_mask_n = 0u;
        sm->first_reason = 0u;
    }
    for (uint8_t i = 0u; i < sm->reason_mask_n; i++) {
        if (sm->reason_mask[i] == reason) {
            goto first;
        }
    }
    if (sm->reason_mask_n < OAMR_SM_R_COUNT) {
        sm->reason_mask[sm->reason_mask_n++] = reason;
    }
first:
    if (sm->first_reason == 0u) {
        sm->first_reason = reason;
    }
}

static bool ack(oamr_sm_t *sm)
{
    bool cleared = false;
    if ((sm->cond & OAMR_SM_C_WCM_LATCHED) != 0u && (sm->cond & OAMR_SM_C_WCM_ACTIVE) == 0u) {
        sm->cond &= (uint16_t)~OAMR_SM_C_WCM_LATCHED;
        cleared = true;
    }
    if ((sm->cond & OAMR_SM_C_INTERLOCK_LATCHED) != 0u) {
        sm->cond &= (uint16_t)~OAMR_SM_C_INTERLOCK_LATCHED;
        cleared = true;
    }
    return cleared;
}

static void spec_error(oamr_sm_t *sm)
{
    sm->spec_errors++;
    sm->motor = OAMR_SM_MOTOR_ZERO; /* fail safe on the unknown, never guess */
}

static void apply(oamr_sm_t *sm, const oamr_sm_event_in_t *ev, unsigned depth)
{
    if (depth > 4u || (unsigned)ev->event >= OAMR_SM_EV_COUNT) {
        spec_error(sm);
        return;
    }
    if ((oamr_sm_not_applicable[ev->event] & BIT(sm->state)) != 0u) {
        spec_error(sm);
        return;
    }
    if (ev->event != OAMR_SM_EV_BOOT && !sm->booted) {
        spec_error(sm); /* nothing is defined before the boot event */
        return;
    }
    const oamr_sm_row_t *row = NULL;
    uint8_t idx = 0u;
    for (; idx < OAMR_SM_ROW_COUNT; idx++) {
        if (row_matches(sm, &oamr_sm_rows[idx], ev)) {
            row = &oamr_sm_rows[idx];
            break;
        }
    }
    if (row == NULL) {
        spec_error(sm);
        return;
    }
    uint8_t reason = template_reason(row->reason, ev->param);
    if (row->reason != OAMR_SM_R_NONE && reason == 0u) {
        spec_error(sm); /* template parameter out of range */
        return;
    }
    sm->fired |= (uint64_t)1u << idx;
    oamr_sm_state_t prev = sm->state;
    sm->cond = (uint16_t)((sm->cond & ~row->set_mask) | (row->set_value & row->set_mask));
    if (ev->event == OAMR_SM_EV_BOOT) {
        sm->booted = true;
        sm->reason_mask_n = 0u;
        sm->first_reason = 0u;
    }
    if (row->to >= 0) {
        sm->state = (oamr_sm_state_t)row->to;
        sm->visited |= (uint8_t)BIT(sm->state);
    }
    if (row->motor >= 0) {
        sm->motor = (oamr_sm_motor_t)row->motor;
    }
    if (sm->state != OAMR_SM_RUN) {
        sm->motor = OAMR_SM_MOTOR_ZERO;
    }
    if ((row->flags & OAMR_SM_ROW_RUN_ENTRY) != 0u || (sm->state == OAMR_SM_RUN && prev != OAMR_SM_RUN)) {
        sm->motor = OAMR_SM_MOTOR_ZERO;
        sm->reason_mask_n = 0u; /* lock episode ends (rev 5 4.1) */
        sm->first_reason = 0u;
    }
    uint8_t result = row->result;
    if ((row->flags & OAMR_SM_ROW_ACK) != 0u) {
        result = ack(sm) ? OAMR_SM_RESULT_ACCEPTED : OAMR_SM_RESULT_REJECTED;
        if (result == OAMR_SM_RESULT_REJECTED) {
            push_reason(sm, OAMR_SM_R_CHARGER_ACK_REJECTED);
        }
    }
    if (result != OAMR_SM_RESULT_NONE && sm->results_n < sizeof(sm->results)) {
        sm->results[sm->results_n++] = result;
    }
    if (reason != 0u) {
        push_reason(sm, reason);
        if ((row->flags & OAMR_SM_ROW_RECORD) != 0u) {
            record(sm, reason, prev);
        }
    }
    if (row->then >= 0) {
        oamr_sm_event_in_t internal = {(oamr_sm_event_t)row->then, false, false, false, 0u};
        apply(sm, &internal, depth + 1u);
    }
}

void oamr_sm_step(oamr_sm_t *sm, const oamr_sm_event_in_t *events, uint8_t n)
{
    sm->reasons_n = 0u;
    sm->results_n = 0u;
    if (n > OAMR_SM_MAX_EVENTS) {
        spec_error(sm);
        return;
    }
    /* Stable sort by priority rank: insertion order inside one rank is kept. */
    uint8_t order[OAMR_SM_MAX_EVENTS];
    uint8_t k = 0u;
    for (uint8_t rank = 0u; rank < 8u; rank++) {
        for (uint8_t i = 0u; i < n; i++) {
            uint8_t r =
                ((unsigned)events[i].event < OAMR_SM_EV_COUNT) ? oamr_sm_event_rank[events[i].event] : 7u;
            if (r == rank) {
                order[k++] = i;
            }
        }
    }
    for (uint8_t i = 0u; i < k; i++) {
        apply(sm, &events[order[i]], 0u);
    }
}

bool oamr_sm_motion_admissible(const oamr_sm_t *sm)
{
    oamr_sm_t probe = *sm;
    oamr_sm_event_in_t ev = {OAMR_SM_EV_MOTION_CMD, false, false, false, 0u};
    uint32_t errs = probe.spec_errors;
    apply(&probe, &ev, 0u);
    return probe.spec_errors == errs && probe.motor == OAMR_SM_MOTOR_FOLLOW;
}

bool oamr_sm_lamp_on(const oamr_sm_t *sm)
{
    return oamr_sm_state_lamp_on[sm->state] != 0u;
}

bool oamr_sm_charge_request(const oamr_sm_t *sm)
{
    return oamr_sm_state_charge_request[sm->state] != 0u;
}

const char *oamr_sm_row_id(uint8_t row)
{
    return (row < OAMR_SM_ROW_COUNT) ? oamr_sm_rows[row].id : "?";
}

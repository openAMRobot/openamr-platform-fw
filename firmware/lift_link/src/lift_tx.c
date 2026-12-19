/* SPDX-License-Identifier: MIT */
/* LANE H, needs two human approvals, one of them Evans. See lift_tx.h: the mapping of the lift link's frames onto the transmit tracker of firmware/transport. */
#include "oamr/lift_tx.h"

#include <stddef.h>

bool oamr_lift_tx_send_cb(void *ctx, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint64_t now_us, uint32_t *token)
{
    oamr_can_tx_class_t mapped;
    oamr_can_tx_result_t result;
    uint32_t seq = 0u;

    if (token != NULL) {
        *token = 0u;
    }
    if (ctx == NULL || frame == NULL) {
        return false;
    }
    switch (cls) {
    case OAMR_LIFT_TX_GRANT:
        mapped = OAMR_CAN_TX_CLASS_TARGET;
        break;
    case OAMR_LIFT_TX_DENY:
        mapped = OAMR_CAN_TX_CLASS_CONTROL;
        break;
    case OAMR_LIFT_TX_OTHER:
    default:
        mapped = OAMR_CAN_TX_CLASS_OTHER;
        break;
    }
    result = oamr_can_tx_send_ex((oamr_can_tx_t *)ctx, frame, frame->id, mapped, now_us, &seq);
    if (result != OAMR_CAN_TX_SENT) { /* a permit frame is never coalesced: only zero velocity frames are */
        return false;
    }
    if (token != NULL) {
        *token = seq;
    }
    return true;
}

oamr_lift_tx_status_t oamr_lift_tx_status_cb(void *ctx, uint32_t token, uint64_t now_us)
{
    oamr_can_tx_t *t = (oamr_can_tx_t *)ctx;
    uint64_t bus_us = 0u;

    if (t == NULL || token == 0u) {
        return OAMR_LIFT_TX_NOT_SENT;
    }
    oamr_can_tx_poll(t, now_us);
    switch (oamr_can_tx_outcome(t, token, &bus_us)) {
    case OAMR_CAN_TX_OUTCOME_PENDING:
        return OAMR_LIFT_TX_PENDING;
    case OAMR_CAN_TX_OUTCOME_TRANSMITTED:
        return OAMR_LIFT_TX_TRANSMITTED;
    case OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED:
    default:
        return OAMR_LIFT_TX_NOT_SENT;
    }
}

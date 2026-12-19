/* SPDX-License-Identifier: MIT */
/* LANE H, needs two human approvals, one of them Evans. See lift_tx.h. */
#include "oamr/lift_tx.h"

#include <stddef.h>

bool oamr_lift_tx_init(oamr_lift_tx_t *t, const oamr_lift_tx_hw_t *hw, void *ctx, uint32_t reserve)
{
    if (t == NULL || hw == NULL || hw->free_level == NULL || hw->add == NULL || hw->pending == NULL || hw->occurred == NULL || hw->cancelled == NULL || hw->cancel == NULL ||
        reserve == 0u) {
        return false;
    }
    *t = (oamr_lift_tx_t){0};
    t->hw = *hw;
    t->ctx = ctx;
    t->reserve = reserve;
    return true;
}

/* Only the outcome of a DENY is asked for afterwards; a GRANT or a heartbeat that settles is counted and forgotten. */
static void remember(oamr_lift_tx_t *t, uint32_t token, oamr_lift_tx_status_t status)
{
    oamr_lift_tx_done_t *d = &t->done[t->done_next % OAMR_LIFT_TX_DONE_RING];

    d->used = true;
    d->token = token;
    d->status = status;
    t->done_next++;
}

void oamr_lift_tx_poll(oamr_lift_tx_t *t)
{
    uint32_t pending;
    uint32_t occurred;
    uint32_t cancelled;
    uint32_t i;

    if (t == NULL || t->tracked == 0u) {
        return;
    }
    pending = t->hw.pending(t->ctx);
    occurred = t->hw.occurred(t->ctx);
    cancelled = t->hw.cancelled(t->ctx);
    for (i = 0u; i < OAMR_LIFT_TX_MAX_ELEMENTS; ++i) {
        const uint32_t bit = UINT32_C(1) << i;
        oamr_lift_tx_element_t *e = &t->element[i];

        if ((t->tracked & bit) == 0u || (pending & bit) != 0u) {
            continue; /* not tracked, or still waiting for the bus */
        }
        if ((occurred & bit) != 0u) {
            t->transmitted++;
            if (e->cancel_requested) {
                t->cancel_lost_race++; /* the frame was on the wire (or arbitrated) before the cancellation took effect */
            }
            if (e->cls == OAMR_LIFT_TX_DENY) {
                remember(t, e->token, OAMR_LIFT_TX_TRANSMITTED);
            }
        } else if ((cancelled & bit) != 0u) {
            if (e->cls == OAMR_LIFT_TX_GRANT) {
                t->grants_cancelled++;
            }
            if (e->cls == OAMR_LIFT_TX_DENY) {
                remember(t, e->token, OAMR_LIFT_TX_NOT_SENT);
            }
        } else {
            t->unknown_completions++; /* neither flag: no claim is made that it went out */
            if (e->cls == OAMR_LIFT_TX_DENY) {
                remember(t, e->token, OAMR_LIFT_TX_NOT_SENT);
            }
        }
        t->tracked &= ~bit;
        e->cancel_requested = false;
    }
}

uint32_t oamr_lift_tx_cancel_grants(oamr_lift_tx_t *t)
{
    uint32_t mask = 0u;
    uint32_t pending;
    uint32_t i;
    uint32_t n = 0u;

    if (t == NULL) {
        return 0u;
    }
    oamr_lift_tx_poll(t); /* what has finished is not a grant to cancel */
    if (t->tracked == 0u) {
        return 0u;
    }
    pending = t->hw.pending(t->ctx);
    for (i = 0u; i < OAMR_LIFT_TX_MAX_ELEMENTS; ++i) {
        const uint32_t bit = UINT32_C(1) << i;

        if ((t->tracked & bit) != 0u && (pending & bit) != 0u && t->element[i].cls == OAMR_LIFT_TX_GRANT && !t->element[i].cancel_requested) {
            mask |= bit;
            t->element[i].cancel_requested = true;
            n++;
        }
    }
    if (mask != 0u) {
        t->hw.cancel(t->ctx, mask);
        t->cancel_requests += n;
    }
    return n;
}

bool oamr_lift_tx_send(oamr_lift_tx_t *t, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint32_t token)
{
    uint32_t need;
    uint32_t index = 0u;

    if (t == NULL) {
        return false;
    }
    if (frame == NULL || (unsigned)cls > (unsigned)OAMR_LIFT_TX_DENY) {
        t->errors++;
        return false;
    }
    oamr_lift_tx_poll(t);
    if (cls != OAMR_LIFT_TX_OTHER) {
        if (oamr_lift_tx_cancel_grants(t) != 0u) { /* an older permit frame that is still queued is superseded by this one */
            oamr_lift_tx_poll(t);                   /* account the cancelled elements before their buffer indexes are reused */
        }
    }
    need = (cls == OAMR_LIFT_TX_DENY) ? 1u : (t->reserve + 1u);
    if (t->hw.free_level(t->ctx) < need) {
        if (cls == OAMR_LIFT_TX_DENY) {
            t->refused_full++;
        } else {
            t->refused_reserved++;
        }
        return false;
    }
    if (!t->hw.add(t->ctx, frame, &index) || index >= OAMR_LIFT_TX_MAX_ELEMENTS) {
        t->errors++;
        return false;
    }
    t->element[index].cls = cls;
    t->element[index].token = token;
    t->element[index].cancel_requested = false;
    t->tracked |= UINT32_C(1) << index;
    t->sent[cls]++;
    return true;
}

oamr_lift_tx_status_t oamr_lift_tx_status(oamr_lift_tx_t *t, uint32_t token)
{
    uint32_t i;

    if (t == NULL) {
        return OAMR_LIFT_TX_NOT_SENT;
    }
    oamr_lift_tx_poll(t);
    for (i = 0u; i < OAMR_LIFT_TX_MAX_ELEMENTS; ++i) {
        if ((t->tracked & (UINT32_C(1) << i)) != 0u && t->element[i].token == token) {
            return OAMR_LIFT_TX_PENDING;
        }
    }
    for (i = 0u; i < OAMR_LIFT_TX_DONE_RING; ++i) {
        if (t->done[i].used && t->done[i].token == token) {
            return t->done[i].status;
        }
    }
    return OAMR_LIFT_TX_NOT_SENT;
}

bool oamr_lift_tx_send_cb(void *ctx, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint32_t token)
{
    return oamr_lift_tx_send((oamr_lift_tx_t *)ctx, frame, cls, token);
}

oamr_lift_tx_status_t oamr_lift_tx_status_cb(void *ctx, uint32_t token)
{
    return oamr_lift_tx_status((oamr_lift_tx_t *)ctx, token);
}

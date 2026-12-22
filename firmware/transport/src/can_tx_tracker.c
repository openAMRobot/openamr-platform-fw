/* SPDX-License-Identifier: MIT */
#include "oamr/can_tx_tracker.h"

#include <stddef.h>
#include <string.h>

static bool is_stop_class(oamr_can_tx_class_t c)
{
    return c == OAMR_CAN_TX_CLASS_CONTROL || c == OAMR_CAN_TX_CLASS_STOP_ZERO;
}

bool oamr_can_tx_init(oamr_can_tx_t *t, const oamr_can_tx_hw_t *hw, void *ctx, uint32_t reserve_target, uint32_t reserve_other)
{
    if (t == NULL || hw == NULL || hw->free_level == NULL || hw->add == NULL || hw->pending == NULL || hw->occurred == NULL || hw->cancelled == NULL ||
        hw->cancel == NULL || reserve_target < reserve_other) {
        return false;
    }
    (void)memset(t, 0, sizeof(*t));
    t->hw = *hw;
    t->ctx = ctx;
    t->reserve_target = reserve_target;
    t->reserve_other = reserve_other;
    return true;
}

oamr_can_tx_class_t oamr_can_tx_classify_canopen(uint32_t id, uint8_t dlc, const uint8_t *data, uint8_t node)
{
    uint8_t i;
    bool zero = true;

    if (data == NULL || dlc > 8u) {
        return OAMR_CAN_TX_CLASS_OTHER;
    }
    if (id == (0x300u + (uint32_t)node) && dlc == 8u) {
        for (i = 0u; i < 8u; ++i) {
            zero = zero && (data[i] == 0u);
        }
        return zero ? OAMR_CAN_TX_CLASS_ZERO : OAMR_CAN_TX_CLASS_TARGET;
    }
    if (id == (0x600u + (uint32_t)node) && dlc == 8u && data[0] == 0x2Bu && data[1] == 0x40u && data[2] == 0x60u && data[3] == 0x00u) {
        const uint16_t cw = (uint16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));

        if (cw == 0x0000u || cw == 0x0002u) {
            return OAMR_CAN_TX_CLASS_CONTROL; /* an expedited download of two bytes to 6040h:00 that is a STOP: disable voltage or quick stop */
        }
        return OAMR_CAN_TX_CLASS_COMMAND; /* the enable sequence (06h, 07h, 0Fh) and the fault reset (80h) are not stop commands: they get no stop priority */
    }
    return OAMR_CAN_TX_CLASS_OTHER;
}

void oamr_can_tx_set_time_source(oamr_can_tx_t *t, uint64_t (*clock)(void *ctx), uint64_t (*fence)(void *ctx))
{
    if (t != NULL) {
        t->clock = clock;
        t->fence = fence;
    }
}

static void remember_done(oamr_can_tx_t *t, const oamr_can_tx_element_t *e, uint64_t bus_us, bool ordered)
{
    oamr_can_tx_done_t *d = &t->done[t->done_next % OAMR_CAN_TX_DONE_RING];

    d->request_us = e->request_us;
    d->accept_us = e->accept_us;
    d->ordered = ordered;
    d->bus_us = bus_us;
    d->id = e->id;
    d->seq = e->seq;
    d->cls = e->cls;
    t->done_next++;
}

/* The outcome of one tracked element, accounted once. The controller clears TXBTO and TXBCF of a buffer when a new request is made for it (TXBAR), so the flags that are set for a tracked
 * element are its own: but they are read BEFORE the buffer is reused (see oamr_can_tx_send_ex), never after the request that reuses it. */
static void complete_element(oamr_can_tx_t *t, uint32_t i, bool occurred_flag, bool cancelled_flag, uint64_t now_us, bool ordered)
{
    oamr_can_tx_element_t *e = &t->element[i];

    if (occurred_flag) {
        t->transmitted++;
        if (e->cancel_requested) {
            t->cancel_lost_race++; /* TX won: the frame was on the wire (or arbitrated) before the cancellation took effect */
        }
        if (is_stop_class(e->cls)) {
            remember_done(t, e, now_us, ordered);
        }
    } else if (cancelled_flag) {
        if (e->cls == OAMR_CAN_TX_CLASS_TARGET) {
            t->targets_cancelled++;
        } else if (e->cls == OAMR_CAN_TX_CLASS_COMMAND) {
            t->commands_cancelled++;
        }
    } else {
        t->unknown_completions++; /* neither flag: no claim is made about the bus time */
        if (is_stop_class(e->cls)) {
            remember_done(t, e, 0u, false);
        }
    }
    t->tracked &= ~(UINT32_C(1) << i);
    e->cls = OAMR_CAN_TX_CLASS_NONE;
    e->cancel_requested = false;
}

void oamr_can_tx_poll(oamr_can_tx_t *t, uint64_t now_us)
{
    uint32_t pending;
    uint32_t occurred;
    uint32_t cancelled;
    uint32_t i;
    bool ordered = false;

    if (t == NULL || t->tracked == 0u) {
        return;
    }
    pending = t->hw.pending(t->ctx);
    occurred = t->hw.occurred(t->ctx);
    cancelled = t->hw.cancelled(t->ctx);
    if ((t->tracked & ~pending) != 0u && t->fence != NULL) {
        now_us = t->fence(t->ctx); /* the time is read AFTER the flags, and the receive path is taken up to date at the same moment */
        ordered = true;
    }
    for (i = 0u; i < OAMR_CAN_TX_MAX_ELEMENTS; ++i) {
        const uint32_t bit = UINT32_C(1) << i;

        if ((t->tracked & bit) == 0u || (pending & bit) != 0u) {
            continue; /* not tracked, or still waiting for the bus */
        }
        complete_element(t, i, (occurred & bit) != 0u, (cancelled & bit) != 0u, now_us, ordered);
    }
}

static uint32_t cancel_pending(oamr_can_tx_t *t, oamr_can_tx_class_t cls, uint64_t now_us)
{
    uint32_t mask = 0u;
    uint32_t pending;
    uint32_t i;
    uint32_t n = 0u;

    if (t == NULL) {
        return 0u;
    }
    oamr_can_tx_poll(t, now_us); /* what has finished is not a frame to cancel */
    if (t->tracked == 0u) {
        return 0u;
    }
    pending = t->hw.pending(t->ctx);
    for (i = 0u; i < OAMR_CAN_TX_MAX_ELEMENTS; ++i) {
        const uint32_t bit = UINT32_C(1) << i;

        if ((t->tracked & bit) != 0u && (pending & bit) != 0u && t->element[i].cls == cls && !t->element[i].cancel_requested) {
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

uint32_t oamr_can_tx_cancel_targets(oamr_can_tx_t *t, uint64_t now_us)
{
    return cancel_pending(t, OAMR_CAN_TX_CLASS_TARGET, now_us);
}

oamr_can_tx_result_t oamr_can_tx_send(oamr_can_tx_t *t, const void *frame, uint32_t id, oamr_can_tx_class_t cls, uint64_t now_us)
{
    return oamr_can_tx_send_ex(t, frame, id, cls, now_us, NULL);
}

/* A waiting (requested, not finished) frame of one of the classes, or NULL. */
static const oamr_can_tx_element_t *waiting_zero(const oamr_can_tx_t *t, bool accept_routine)
{
    const uint32_t pending = t->hw.pending(t->ctx);
    uint32_t i;

    for (i = 0u; i < OAMR_CAN_TX_MAX_ELEMENTS; ++i) {
        const uint32_t bit = UINT32_C(1) << i;
        const oamr_can_tx_element_t *e = &t->element[i];

        if ((t->tracked & bit) != 0u && (pending & bit) != 0u && !e->cancel_requested &&
            (e->cls == OAMR_CAN_TX_CLASS_STOP_ZERO || (accept_routine && e->cls == OAMR_CAN_TX_CLASS_ZERO))) {
            return e;
        }
    }
    return NULL;
}

oamr_can_tx_result_t oamr_can_tx_send_ex(oamr_can_tx_t *t, const void *frame, uint32_t id, oamr_can_tx_class_t cls, uint64_t now_us, uint32_t *seq)
{
    uint32_t free_level;
    uint32_t need = 1u;
    uint32_t index = 0u;
    uint32_t pre_occurred;
    uint32_t pre_cancelled;
    uint32_t bit;
    uint64_t pre_us = now_us;
    bool pre_ordered = false;

    if (seq != NULL) {
        *seq = 0u;
    }
    if (t == NULL || frame == NULL || cls == OAMR_CAN_TX_CLASS_NONE || (unsigned)cls > (unsigned)OAMR_CAN_TX_CLASS_COMMAND) {
        if (t != NULL) {
            t->errors++;
        }
        return OAMR_CAN_TX_ERROR;
    }
    oamr_can_tx_poll(t, now_us);
    if (is_stop_class(cls) || cls == OAMR_CAN_TX_CLASS_ZERO) {
        uint32_t n = oamr_can_tx_cancel_targets(t, now_us); /* the targets that are still queued are obsolete the moment a stop, or a zero, is queued behind them */

        if (cls == OAMR_CAN_TX_CLASS_CONTROL) {
            n += cancel_pending(t, OAMR_CAN_TX_CLASS_COMMAND, now_us); /* and so is every queued command: none may drain after the stop controlword (22 Dec follow-up check, F2) */
        }
        if (n != 0u) {
            oamr_can_tx_poll(t, now_us); /* account the cancelled elements before their buffer indexes are reused */
        }
    }
    if (cls == OAMR_CAN_TX_CLASS_ZERO || cls == OAMR_CAN_TX_CLASS_STOP_ZERO) {
        const oamr_can_tx_element_t *w = waiting_zero(t, cls == OAMR_CAN_TX_CLASS_ZERO);

        if (w != NULL) {
            t->coalesced++; /* a zero is waiting: it serves this one, no element is used */
            if (seq != NULL) {
                *seq = w->seq;
            }
            return OAMR_CAN_TX_COALESCED;
        }
    }
    free_level = t->hw.free_level(t->ctx);
    if (cls == OAMR_CAN_TX_CLASS_TARGET) {
        need = t->reserve_target + 1u;
    } else if (cls == OAMR_CAN_TX_CLASS_OTHER || cls == OAMR_CAN_TX_CLASS_COMMAND || cls == OAMR_CAN_TX_CLASS_ZERO) {
        need = t->reserve_other + 1u;
    }
    if (free_level < need) {
        if (is_stop_class(cls)) {
            t->refused_full++;
            return OAMR_CAN_TX_REFUSED_FULL;
        }
        t->refused_reserved++;
        return OAMR_CAN_TX_REFUSED_RESERVED;
    }
    pre_occurred = t->hw.occurred(t->ctx); /* the completion flags as they are the moment before the controller may reuse a buffer */
    pre_cancelled = t->hw.cancelled(t->ctx);
    if ((t->tracked & (pre_occurred | pre_cancelled)) != 0u && t->fence != NULL) {
        pre_us = t->fence(t->ctx); /* a completion that the poll did not see: dated after the flags, with the receive path up to date */
        pre_ordered = true;
    }
    if (!t->hw.add(t->ctx, frame, &index) || index >= OAMR_CAN_TX_MAX_ELEMENTS) {
        t->errors++;
        return OAMR_CAN_TX_ERROR;
    }
    bit = UINT32_C(1) << index;
    if ((t->tracked & bit) != 0u) {
        /* The element that used this buffer finished after the last poll and the controller has reused the buffer already: its outcome is accounted now, from the flags as they were before the reuse. */
        complete_element(t, index, (pre_occurred & bit) != 0u, (pre_cancelled & bit) != 0u, pre_us, pre_ordered);
        t->retired_before_reuse++;
    }
    t->element[index].cls = cls;
    t->element[index].id = id;
    t->element[index].request_us = now_us;
    t->element[index].accept_us = (t->clock != NULL) ? t->clock(t->ctx) : now_us; /* the acceptance boundary: after the controller took the frame */
    t->element[index].cancel_requested = false;
    t->next_seq++;
    if (t->next_seq == 0u) {
        t->next_seq = 1u;
    }
    t->element[index].seq = t->next_seq;
    t->tracked |= bit;
    t->sent[cls]++;
    if (seq != NULL) {
        *seq = t->next_seq;
    }
    return OAMR_CAN_TX_SENT;
}

oamr_can_tx_outcome_t oamr_can_tx_outcome(const oamr_can_tx_t *t, uint32_t seq, uint64_t *bus_us)
{
    uint32_t i;

    if (bus_us != NULL) {
        *bus_us = 0u;
    }
    if (t == NULL || seq == 0u) {
        return OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED;
    }
    for (i = 0u; i < OAMR_CAN_TX_MAX_ELEMENTS; ++i) {
        if ((t->tracked & (UINT32_C(1) << i)) != 0u && t->element[i].seq == seq) {
            return OAMR_CAN_TX_OUTCOME_PENDING;
        }
    }
    for (i = 0u; i < OAMR_CAN_TX_DONE_RING; ++i) {
        const oamr_can_tx_done_t *d = &t->done[i];

        if (d->cls != OAMR_CAN_TX_CLASS_NONE && d->seq == seq) {
            if (d->bus_us != 0u) {
                if (bus_us != NULL) {
                    *bus_us = d->bus_us;
                }
                return OAMR_CAN_TX_OUTCOME_TRANSMITTED;
            }
            return OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED;
        }
    }
    return (seq > t->next_seq) ? OAMR_CAN_TX_OUTCOME_PENDING : OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED; /* never issued yet, or finished and no longer kept: the evidence is gone */
}

oamr_can_tx_outcome_t oamr_can_tx_ordered_outcome(const oamr_can_tx_t *t, uint32_t seq, uint64_t *bus_us)
{
    uint32_t i;
    const oamr_can_tx_outcome_t o = oamr_can_tx_outcome(t, seq, bus_us);

    if (o != OAMR_CAN_TX_OUTCOME_TRANSMITTED) {
        return o;
    }
    for (i = 0u; i < OAMR_CAN_TX_DONE_RING; ++i) {
        const oamr_can_tx_done_t *d = &t->done[i];

        if (d->cls != OAMR_CAN_TX_CLASS_NONE && d->seq == seq) {
            return d->ordered ? OAMR_CAN_TX_OUTCOME_TRANSMITTED : OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED;
        }
    }
    return OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED;
}

uint64_t oamr_can_tx_accept_time(const oamr_can_tx_t *t, uint32_t seq)
{
    uint32_t i;

    if (t == NULL || seq == 0u) {
        return 0u;
    }
    for (i = 0u; i < OAMR_CAN_TX_MAX_ELEMENTS; ++i) {
        if ((t->tracked & (UINT32_C(1) << i)) != 0u && t->element[i].seq == seq) {
            return t->element[i].accept_us;
        }
    }
    for (i = 0u; i < OAMR_CAN_TX_DONE_RING; ++i) {
        if (t->done[i].cls != OAMR_CAN_TX_CLASS_NONE && t->done[i].seq == seq) {
            return t->done[i].accept_us;
        }
    }
    return 0u;
}

uint64_t oamr_can_tx_first_bus_time_since(const oamr_can_tx_t *t, uint64_t request_us)
{
    uint32_t i;
    const oamr_can_tx_done_t *best = NULL;

    if (t == NULL || request_us == 0u) {
        return 0u;
    }
    for (i = 0u; i < OAMR_CAN_TX_DONE_RING; ++i) {
        const oamr_can_tx_done_t *d = &t->done[i];

        if (d->cls != OAMR_CAN_TX_CLASS_NONE && d->request_us >= request_us && (best == NULL || d->request_us < best->request_us)) {
            best = d;
        }
    }
    return (best != NULL) ? best->bus_us : 0u;
}

uint64_t oamr_can_tx_bus_time_of(const oamr_can_tx_t *t, uint64_t request_us)
{
    uint32_t i;

    if (t == NULL || request_us == 0u) {
        return 0u;
    }
    for (i = 0u; i < OAMR_CAN_TX_DONE_RING; ++i) {
        if (t->done[i].request_us == request_us && t->done[i].cls != OAMR_CAN_TX_CLASS_NONE) {
            return t->done[i].bus_us;
        }
    }
    return 0u;
}

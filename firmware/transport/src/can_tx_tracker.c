/* SPDX-License-Identifier: MIT */
#include "oamr/can_tx_tracker.h"

#include <stddef.h>
#include <string.h>

static bool is_stop_class(oamr_can_tx_class_t c)
{
    return c == OAMR_CAN_TX_CLASS_CONTROL || c == OAMR_CAN_TX_CLASS_ZERO;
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
        return OAMR_CAN_TX_CLASS_CONTROL; /* an expedited download of two bytes to 6040h:00 */
    }
    return OAMR_CAN_TX_CLASS_OTHER;
}

static void remember_done(oamr_can_tx_t *t, const oamr_can_tx_element_t *e, uint64_t bus_us)
{
    oamr_can_tx_done_t *d = &t->done[t->done_next % OAMR_CAN_TX_DONE_RING];

    d->request_us = e->request_us;
    d->bus_us = bus_us;
    d->id = e->id;
    d->seq = e->seq;
    d->cls = e->cls;
    t->done_next++;
}

void oamr_can_tx_poll(oamr_can_tx_t *t, uint64_t now_us)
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
    for (i = 0u; i < OAMR_CAN_TX_MAX_ELEMENTS; ++i) {
        const uint32_t bit = UINT32_C(1) << i;
        oamr_can_tx_element_t *e = &t->element[i];

        if ((t->tracked & bit) == 0u || (pending & bit) != 0u) {
            continue; /* not tracked, or still waiting for the bus */
        }
        if ((occurred & bit) != 0u) {
            t->transmitted++;
            if (e->cancel_requested) {
                t->cancel_lost_race++; /* TX won: the frame was on the wire (or arbitrated) before the cancellation took effect */
            }
            if (is_stop_class(e->cls)) {
                remember_done(t, e, now_us);
            }
        } else if ((cancelled & bit) != 0u) {
            if (e->cls == OAMR_CAN_TX_CLASS_TARGET) {
                t->targets_cancelled++;
            }
        } else {
            t->unknown_completions++; /* neither flag: no claim is made about the bus time */
            if (is_stop_class(e->cls)) {
                remember_done(t, e, 0u);
            }
        }
        t->tracked &= ~bit;
        e->cls = OAMR_CAN_TX_CLASS_NONE;
        e->cancel_requested = false;
    }
}

uint32_t oamr_can_tx_cancel_targets(oamr_can_tx_t *t, uint64_t now_us)
{
    uint32_t mask = 0u;
    uint32_t pending;
    uint32_t i;
    uint32_t n = 0u;

    if (t == NULL) {
        return 0u;
    }
    oamr_can_tx_poll(t, now_us); /* what has finished is not a target to cancel */
    if (t->tracked == 0u) {
        return 0u;
    }
    pending = t->hw.pending(t->ctx);
    for (i = 0u; i < OAMR_CAN_TX_MAX_ELEMENTS; ++i) {
        const uint32_t bit = UINT32_C(1) << i;

        if ((t->tracked & bit) != 0u && (pending & bit) != 0u && t->element[i].cls == OAMR_CAN_TX_CLASS_TARGET && !t->element[i].cancel_requested) {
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

oamr_can_tx_result_t oamr_can_tx_send(oamr_can_tx_t *t, const void *frame, uint32_t id, oamr_can_tx_class_t cls, uint64_t now_us)
{
    return oamr_can_tx_send_ex(t, frame, id, cls, now_us, NULL);
}

oamr_can_tx_result_t oamr_can_tx_send_ex(oamr_can_tx_t *t, const void *frame, uint32_t id, oamr_can_tx_class_t cls, uint64_t now_us, uint32_t *seq)
{
    uint32_t free_level;
    uint32_t need = 1u;
    uint32_t index = 0u;

    if (seq != NULL) {
        *seq = 0u;
    }
    if (t == NULL || frame == NULL || cls == OAMR_CAN_TX_CLASS_NONE || (unsigned)cls > (unsigned)OAMR_CAN_TX_CLASS_OTHER) {
        if (t != NULL) {
            t->errors++;
        }
        return OAMR_CAN_TX_ERROR;
    }
    oamr_can_tx_poll(t, now_us);
    if (is_stop_class(cls)) {
        if (oamr_can_tx_cancel_targets(t, now_us) != 0u) { /* the targets that are still queued are obsolete the moment the stop traffic starts */
            oamr_can_tx_poll(t, now_us); /* account the cancelled elements before their buffer indexes are reused */
        }
    }
    free_level = t->hw.free_level(t->ctx);
    if (cls == OAMR_CAN_TX_CLASS_TARGET) {
        need = t->reserve_target + 1u;
    } else if (cls == OAMR_CAN_TX_CLASS_OTHER) {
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
    if (!t->hw.add(t->ctx, frame, &index) || index >= OAMR_CAN_TX_MAX_ELEMENTS) {
        t->errors++;
        return OAMR_CAN_TX_ERROR;
    }
    t->element[index].cls = cls;
    t->element[index].id = id;
    t->element[index].request_us = now_us;
    t->element[index].cancel_requested = false;
    t->next_seq++;
    if (t->next_seq == 0u) {
        t->next_seq = 1u;
    }
    t->element[index].seq = t->next_seq;
    t->tracked |= UINT32_C(1) << index;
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

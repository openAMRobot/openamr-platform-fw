/* SPDX-License-Identifier: MIT */
#include "oamr/can_tx_queue.h"

#include <string.h>

static void sat_add(uint32_t *v, uint32_t n)
{
    *v = (UINT32_MAX - *v < n) ? UINT32_MAX : *v + n;
}

oamr_status_t oamr_can_tx_queue_init(oamr_can_tx_queue_t *q)
{
    if (q == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(q, 0, sizeof(*q));
    if (oamr_bounded_queue_init(&q->queue, q->storage, sizeof(q->storage),
                                sizeof(oamr_can_frame_t),
                                OAMR_CAN_TX_QUEUE_CAPACITY) != OAMR_STATUS_OK) {
        return OAMR_STATUS_INVALID;
    }
    q->initialized = true;
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_can_tx_queue_push(oamr_can_tx_queue_t *q, const oamr_can_frame_t *frame)
{
    oamr_status_t st;
    size_t n;

    if (q == NULL || !q->initialized) {
        return OAMR_STATUS_INVALID;
    }
    if (frame == NULL || !oamr_can_frame_is_valid(frame)) {
        sat_add(&q->counters.rejected_invalid, 1u);
        return OAMR_STATUS_INVALID;
    }
    st = oamr_bounded_queue_push(&q->queue, frame);
    if (st == OAMR_STATUS_OVERFLOW) {
        sat_add(&q->counters.rejected_full, 1u);
        return st;
    }
    if (st != OAMR_STATUS_OK) {
        sat_add(&q->counters.rejected_invalid, 1u);
        return st;
    }
    sat_add(&q->counters.pushed, 1u);
    n = oamr_bounded_queue_count(&q->queue);
    if (n > q->counters.high_water) {
        q->counters.high_water = (uint32_t)n;
    }
    return OAMR_STATUS_OK;
}

size_t oamr_can_tx_queue_drain(oamr_can_tx_queue_t *q, size_t free_slots,
                               oamr_can_tx_submit_fn submit, void *ctx)
{
    size_t done = 0u;
    oamr_can_frame_t f;

    if (q == NULL || !q->initialized || submit == NULL) {
        return 0u;
    }
    while (done < free_slots && oamr_bounded_queue_pop(&q->queue, &f) == OAMR_STATUS_OK) {
        if (submit(ctx, &f)) {
            sat_add(&q->counters.submitted, 1u);
        } else {
            sat_add(&q->counters.submit_failed, 1u);
        }
        ++done;
    }
    return done;
}

size_t oamr_can_tx_queue_flush(oamr_can_tx_queue_t *q)
{
    size_t n;

    if (q == NULL || !q->initialized) {
        return 0u;
    }
    n = oamr_bounded_queue_count(&q->queue);
    (void)oamr_bounded_queue_reset(&q->queue);
    sat_add(&q->counters.flushed, (uint32_t)n);
    sat_add(&q->counters.flushes, 1u);
    return n;
}

void oamr_can_tx_queue_on_complete(oamr_can_tx_queue_t *q, uint32_t frames)
{
    if (q != NULL) {
        sat_add(&q->counters.completed, frames);
    }
}

void oamr_can_tx_queue_on_abort(oamr_can_tx_queue_t *q, uint32_t frames)
{
    if (q != NULL) {
        sat_add(&q->counters.aborted, frames);
    }
}

size_t oamr_can_tx_queue_count(const oamr_can_tx_queue_t *q)
{
    return (q == NULL || !q->initialized) ? 0u : oamr_bounded_queue_count(&q->queue);
}

void oamr_can_tx_record_reset(oamr_can_tx_record_t *r)
{
    if (r != NULL) {
        (void)memset(r, 0, sizeof(*r));
    }
}

bool oamr_can_tx_record_submit(void *record, const oamr_can_frame_t *frame)
{
    oamr_can_tx_record_t *r = (oamr_can_tx_record_t *)record;

    if (r == NULL || frame == NULL) {
        return false;
    }
    r->frames[r->next] = *frame;
    r->next = (r->next + 1u) % OAMR_CAN_TX_RECORD_DEPTH;
    if (r->held < OAMR_CAN_TX_RECORD_DEPTH) {
        r->held += 1u;
    }
    sat_add(&r->total, 1u);
    return true;
}

bool oamr_can_tx_record_get(const oamr_can_tx_record_t *r, uint32_t newest_index,
                            oamr_can_frame_t *out)
{
    if (r == NULL || out == NULL || newest_index >= r->held) {
        return false;
    }
    *out = r->frames[(r->next + OAMR_CAN_TX_RECORD_DEPTH - 1u - newest_index) %
                     OAMR_CAN_TX_RECORD_DEPTH];
    return true;
}

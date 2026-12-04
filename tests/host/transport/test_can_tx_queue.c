/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/can_tx_queue.h"

#include <string.h>

static oamr_can_frame_t frame(uint32_t id)
{
    oamr_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id = id;
    f.id_type = OAMR_CAN_ID_STANDARD;
    f.dlc = 2u;
    f.data[0] = (uint8_t)id;
    return f;
}

static unsigned hw_accepts;
static unsigned hw_calls;
static uint32_t hw_ids[64];

static bool hw_submit(void *ctx, const oamr_can_frame_t *f)
{
    (void)ctx;
    if (hw_calls < 64u) {
        hw_ids[hw_calls] = f->id;
    }
    hw_calls++;
    if (hw_accepts == 0u) {
        return false;
    }
    hw_accepts--;
    return true;
}

static void order_and_slots(void)
{
    oamr_can_tx_queue_t q;
    uint32_t i;
    CHECK(oamr_can_tx_queue_init(&q) == OAMR_STATUS_OK);
    for (i = 0; i < 5u; ++i) {
        oamr_can_frame_t f = frame(0x600u + i);
        CHECK(oamr_can_tx_queue_push(&q, &f) == OAMR_STATUS_OK);
    }
    hw_calls = 0;
    hw_accepts = 100;
    CHECK(oamr_can_tx_queue_drain(&q, 3u, hw_submit, NULL) == 3u);
    CHECK(hw_ids[0] == 0x600u && hw_ids[1] == 0x601u && hw_ids[2] == 0x602u);
    CHECK(oamr_can_tx_queue_count(&q) == 2u);
    CHECK(oamr_can_tx_queue_drain(&q, 0u, hw_submit, NULL) == 0u);
    CHECK(oamr_can_tx_queue_drain(&q, 8u, hw_submit, NULL) == 2u);
    CHECK(hw_ids[4] == 0x604u);
    CHECK(q.counters.pushed == 5u && q.counters.submitted == 5u);
    CHECK(q.counters.high_water == 5u);
    oamr_can_tx_queue_on_complete(&q, 4u);
    oamr_can_tx_queue_on_abort(&q, 1u);
    CHECK(q.counters.completed == 4u && q.counters.aborted == 1u);
}

static void full_rejects_and_counts(void)
{
    oamr_can_tx_queue_t q;
    uint32_t i;
    CHECK(oamr_can_tx_queue_init(&q) == OAMR_STATUS_OK);
    for (i = 0; i < OAMR_CAN_TX_QUEUE_CAPACITY; ++i) {
        oamr_can_frame_t f = frame(i);
        CHECK(oamr_can_tx_queue_push(&q, &f) == OAMR_STATUS_OK);
    }
    oamr_can_frame_t extra = frame(0x7FFu);
    CHECK(oamr_can_tx_queue_push(&q, &extra) == OAMR_STATUS_OVERFLOW);
    CHECK(q.counters.rejected_full == 1u);
    hw_calls = 0;
    hw_accepts = 100;
    CHECK(oamr_can_tx_queue_drain(&q, 100u, hw_submit, NULL) == OAMR_CAN_TX_QUEUE_CAPACITY);
    CHECK(hw_ids[0] == 0u); /* oldest kept, newest rejected */
}

static void invalid_frames_rejected(void)
{
    oamr_can_tx_queue_t q;
    CHECK(oamr_can_tx_queue_push(NULL, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_can_tx_queue_init(&q) == OAMR_STATUS_OK);
    oamr_can_frame_t f = frame(0x800u); /* not a standard ID */
    CHECK(oamr_can_tx_queue_push(&q, &f) == OAMR_STATUS_INVALID);
    f = frame(0x100u);
    f.dlc = 9u;
    CHECK(oamr_can_tx_queue_push(&q, &f) == OAMR_STATUS_INVALID);
    CHECK(oamr_can_tx_queue_push(&q, NULL) == OAMR_STATUS_INVALID);
    CHECK(q.counters.rejected_invalid == 3u && oamr_can_tx_queue_count(&q) == 0u);
    CHECK(oamr_can_tx_queue_drain(&q, 1u, NULL, NULL) == 0u);
}

static void submit_failure_drops_and_counts(void)
{
    oamr_can_tx_queue_t q;
    CHECK(oamr_can_tx_queue_init(&q) == OAMR_STATUS_OK);
    oamr_can_frame_t a = frame(1u);
    oamr_can_frame_t b = frame(2u);
    CHECK(oamr_can_tx_queue_push(&q, &a) == OAMR_STATUS_OK);
    CHECK(oamr_can_tx_queue_push(&q, &b) == OAMR_STATUS_OK);
    hw_calls = 0;
    hw_accepts = 1;
    CHECK(oamr_can_tx_queue_drain(&q, 8u, hw_submit, NULL) == 2u);
    CHECK(q.counters.submitted == 1u && q.counters.submit_failed == 1u);
    CHECK(oamr_can_tx_queue_count(&q) == 0u);
}

static void flush_on_bus_off(void)
{
    oamr_can_tx_queue_t q;
    uint32_t i;
    CHECK(oamr_can_tx_queue_init(&q) == OAMR_STATUS_OK);
    for (i = 0; i < 4u; ++i) {
        oamr_can_frame_t f = frame(0x301u);
        CHECK(oamr_can_tx_queue_push(&q, &f) == OAMR_STATUS_OK);
    }
    CHECK(oamr_can_tx_queue_flush(&q) == 4u);
    CHECK(q.counters.flushed == 4u && q.counters.flushes == 1u);
    hw_calls = 0;
    hw_accepts = 100;
    CHECK(oamr_can_tx_queue_drain(&q, 8u, hw_submit, NULL) == 0u);
    CHECK(hw_calls == 0u); /* nothing stale reaches the bus after recovery */
}

static void recorder_keeps_newest(void)
{
    oamr_can_tx_record_t r;
    oamr_can_frame_t out;
    uint32_t i;
    oamr_can_tx_record_reset(&r);
    CHECK(!oamr_can_tx_record_get(&r, 0u, &out));
    for (i = 0; i < OAMR_CAN_TX_RECORD_DEPTH + 10u; ++i) {
        oamr_can_frame_t f = frame(i);
        CHECK(oamr_can_tx_record_submit(&r, &f));
    }
    CHECK(r.total == OAMR_CAN_TX_RECORD_DEPTH + 10u);
    CHECK(oamr_can_tx_record_get(&r, 0u, &out) && out.id == OAMR_CAN_TX_RECORD_DEPTH + 9u);
    CHECK(oamr_can_tx_record_get(&r, OAMR_CAN_TX_RECORD_DEPTH - 1u, &out) && out.id == 10u);
    CHECK(!oamr_can_tx_record_get(&r, OAMR_CAN_TX_RECORD_DEPTH, &out));
    CHECK(!oamr_can_tx_record_submit(NULL, &out));

    /* Queue drained into the recorder: the no-output adapter. */
    oamr_can_tx_queue_t q;
    oamr_can_tx_record_reset(&r);
    CHECK(oamr_can_tx_queue_init(&q) == OAMR_STATUS_OK);
    oamr_can_frame_t f = frame(0x000u);
    CHECK(oamr_can_tx_queue_push(&q, &f) == OAMR_STATUS_OK);
    CHECK(oamr_can_tx_queue_drain(&q, 8u, oamr_can_tx_record_submit, &r) == 1u);
    CHECK(r.total == 1u && q.counters.submitted == 1u);
}

int main(void)
{
    RUN(order_and_slots);
    RUN(full_rejects_and_counts);
    RUN(invalid_frames_rejected);
    RUN(submit_failure_drops_and_counts);
    RUN(flush_on_bus_off);
    RUN(recorder_keeps_newest);
    return TEST_END();
}

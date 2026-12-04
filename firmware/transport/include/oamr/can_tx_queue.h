/* SPDX-License-Identifier: MIT */
/*
 * Bounded CAN transmit queue with completion and error accounting, and a
 * no-output recording sink.
 *
 * The queue sits between a protocol stack that produces frames (the ZLAC
 * backend on CAN1) and a hardware TX FIFO with a few slots. push() never
 * blocks: a full queue rejects the new frame and counts it. drain() hands
 * queued frames to a submit callback while the hardware reports free slots.
 * A submit failure drops that frame and counts it (the protocol layer has its
 * own timeouts). flush() drops every queued frame, for bus-off: frames
 * queued before a bus-off are stale and are never sent after recovery.
 *
 * Not synchronized: callers serialize against ISRs (completion callbacks
 * only touch counters through on_complete/on_abort).
 *
 * The recording sink stores the last OAMR_CAN_TX_RECORD_DEPTH frames and a
 * total count, and sends nothing. Host tests and the no-output board build
 * use it to show what would have been sent.
 */
#ifndef OAMR_CAN_TX_QUEUE_H
#define OAMR_CAN_TX_QUEUE_H

#include "oamr/bounded_queue.h"
#include "oamr/can_frame.h"
#include "oamr/status.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_CAN_TX_QUEUE_CAPACITY 16u
#define OAMR_CAN_TX_RECORD_DEPTH 64u

typedef struct {
    uint32_t pushed;        /* accepted into the queue */
    uint32_t rejected_full; /* queue full: frame not queued */
    uint32_t rejected_invalid;
    uint32_t submitted;     /* handed to hardware */
    uint32_t submit_failed; /* hardware refused: frame dropped */
    uint32_t completed;     /* hardware reported transmitted */
    uint32_t aborted;       /* hardware reported aborted */
    uint32_t flushed;       /* dropped by flush (bus-off) */
    uint32_t flushes;
    uint32_t high_water;    /* most frames ever queued at once */
} oamr_can_tx_counters_t;

typedef struct {
    oamr_bounded_queue_t queue;
    oamr_can_frame_t storage[OAMR_CAN_TX_QUEUE_CAPACITY];
    oamr_can_tx_counters_t counters;
    bool initialized;
} oamr_can_tx_queue_t;

/* Returns true if the hardware accepted the frame. */
typedef bool (*oamr_can_tx_submit_fn)(void *ctx, const oamr_can_frame_t *frame);

oamr_status_t oamr_can_tx_queue_init(oamr_can_tx_queue_t *q);
/* OAMR_STATUS_OK, OAMR_STATUS_OVERFLOW (full) or OAMR_STATUS_INVALID. */
oamr_status_t oamr_can_tx_queue_push(oamr_can_tx_queue_t *q, const oamr_can_frame_t *frame);
/* Submit up to free_slots frames in order. Returns the number handed to
 * submit (accepted or not). */
size_t oamr_can_tx_queue_drain(oamr_can_tx_queue_t *q, size_t free_slots,
                               oamr_can_tx_submit_fn submit, void *ctx);
/* Drop every queued frame; returns how many. */
size_t oamr_can_tx_queue_flush(oamr_can_tx_queue_t *q);
void oamr_can_tx_queue_on_complete(oamr_can_tx_queue_t *q, uint32_t frames);
void oamr_can_tx_queue_on_abort(oamr_can_tx_queue_t *q, uint32_t frames);
size_t oamr_can_tx_queue_count(const oamr_can_tx_queue_t *q);

typedef struct {
    oamr_can_frame_t frames[OAMR_CAN_TX_RECORD_DEPTH]; /* ring, oldest overwritten */
    uint32_t total;                                    /* frames ever recorded (saturates) */
    uint32_t next;                                     /* ring write position */
    uint32_t held;                                     /* frames in the ring */
} oamr_can_tx_record_t;

void oamr_can_tx_record_reset(oamr_can_tx_record_t *r);
/* oamr_can_tx_submit_fn shape: records the frame, always "accepted". */
bool oamr_can_tx_record_submit(void *record, const oamr_can_frame_t *frame);
/* i-th most recent frame (0 = newest); false if not held. */
bool oamr_can_tx_record_get(const oamr_can_tx_record_t *r, uint32_t newest_index,
                            oamr_can_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_CAN_TX_QUEUE_H */

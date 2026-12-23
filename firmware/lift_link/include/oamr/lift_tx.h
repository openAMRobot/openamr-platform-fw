/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_TX_H
#define OAMR_LIFT_TX_H
/*
 * The transmit side of the lift bus (FDCAN3) as the lift permit needs it (independent firmware audit, 19 Dec spot-check, finding H3: delivery). LANE H: needs two
 * human approvals, one of them Evans; nothing is powered with it before approval.
 *
 * The defect: the permit link treated "the controller accepted the frame into its transmit FIFO" as "the frame went out". The FIFO is strictly in order and auto-retries,
 * so a GRANT that was accepted earlier can still be pending ahead of the DENY of a withdrawal, and heartbeat and NMT frames compete for the same few elements.
 *
 * There is ONE mechanism for that on this firmware, the transmit tracker of firmware/transport (can_tx_tracker.h, finding H2 of the motion path): this file is only the
 * mapping of the lift link's vocabulary onto it, not a second tracker. The mapping:
 *   GRANT (a permit frame whose flag is 1)  is the tracker's TARGET: accepted only while more than reserve_target elements are free, and CANCELLED when a stop-class frame is queued;
 *   DENY  (a permit frame whose flag is 0)  is its CONTROL, a stop-class frame: it may use the last element, it cancels the grants that are still queued before it is queued,
 *                                           and its identity (the sequence of oamr_can_tx_send_ex) is kept after its completion, so that "what became of THIS deny" has an answer;
 *   OTHER (heartbeat, NMT)                  is its OTHER: accepted only while more than reserve_other elements are free.
 * ACCEPTANCE is told from COMPLETION by oamr_can_tx_outcome(): PENDING (accepted, still waiting for the bus), TRANSMITTED (the controller reports the transmission: TXBTO, for this
 * very request) or NOT_SENT (cancelled, finished with no flag, or no longer known). Only TRANSMITTED is a delivery, and it is the controller's report that the frame went out, not proof
 * that CTL-017 received or acted on it. The free level after a cancel in FIFO mode and the order after a bus error are first power-up items (checklist item 49).
 */
#include "oamr/can_tx_tracker.h"
#include "oamr/co_frame.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OAMR_LIFT_TX_OTHER = 0, /* heartbeat, NMT */
    OAMR_LIFT_TX_GRANT,     /* a permit frame, flag 1 */
    OAMR_LIFT_TX_DENY       /* a permit frame, flag 0 */
} oamr_lift_tx_class_t;

typedef enum {
    OAMR_LIFT_TX_PENDING = 0, /* accepted by the controller, not transmitted yet */
    OAMR_LIFT_TX_TRANSMITTED, /* the controller reports the transmission */
    OAMR_LIFT_TX_NOT_SENT     /* cancelled, flushed or unknown: it did not (or may not) go out */
} oamr_lift_tx_status_t;

/* The two callbacks of the link (oamr/lift_link.h) on a tracker; ctx is the oamr_can_tx_t. send_cb: *token is the identity of the accepted frame (never 0; 0 when it was not accepted). */
bool oamr_lift_tx_send_cb(void *ctx, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint64_t now_us, uint32_t *token);
oamr_lift_tx_status_t oamr_lift_tx_status_cb(void *ctx, uint32_t token, uint64_t now_us);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_TX_H */

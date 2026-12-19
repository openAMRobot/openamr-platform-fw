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
 * What this module does, on top of the controller's registers (TXBRP request pending, TXBTO transmission occurred, TXBCF cancellation finished, TXBCR cancel):
 *   - every frame has a CLASS: GRANT (a permit frame whose flag is 1), DENY (a permit frame whose flag is 0) or OTHER (heartbeat, NMT);
 *   - ROOM is reserved for the DENY: a GRANT or an OTHER frame is accepted only while more than reserve elements are free; a DENY may use the last element;
 *   - a permit frame (GRANT or DENY) SUPERSEDES the GRANTs that are still pending: their cancellation is requested before the new frame is queued. A cancel only succeeds
 *     on an element that is not yet on the wire; one that was transmitted all the same is counted (cancel_lost_race) and was, by the order of the FIFO, on the bus BEFORE
 *     the frame that superseded it;
 *   - ACCEPTANCE is told from COMPLETION: oamr_lift_tx_status() says PENDING (accepted, still waiting for the bus), TRANSMITTED (the controller reports the transmission:
 *     TXBTO) or NOT_SENT (cancelled, flushed, or no longer known). Only TRANSMITTED is a delivery, and it is the controller's report that the frame went out, not proof that
 *     CTL-017 received or acted on it.
 * The behaviour of the real controller (the free level after a cancellation in FIFO mode, the order after a bus error) is a first power-up item; the host tests run on a model.
 */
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

#define OAMR_LIFT_TX_MAX_ELEMENTS 32u
#define OAMR_LIFT_TX_DONE_RING 8u

typedef struct {
    uint32_t (*free_level)(void *ctx);                                       /* free elements of the transmit FIFO */
    bool (*add)(void *ctx, const oamr_co_frame_t *frame, uint32_t *element); /* queue it; *element is the buffer index the controller used */
    uint32_t (*pending)(void *ctx);                                          /* TXBRP */
    uint32_t (*occurred)(void *ctx);                                         /* TXBTO */
    uint32_t (*cancelled)(void *ctx);                                        /* TXBCF */
    void (*cancel)(void *ctx, uint32_t mask);                                /* TXBCR */
} oamr_lift_tx_hw_t;

typedef struct {
    oamr_lift_tx_class_t cls;
    uint32_t token;
    bool cancel_requested;
} oamr_lift_tx_element_t;

typedef struct {
    bool used;
    uint32_t token;
    oamr_lift_tx_status_t status;
} oamr_lift_tx_done_t;

typedef struct {
    oamr_lift_tx_hw_t hw;
    void *ctx;
    uint32_t reserve;
    uint32_t tracked;
    oamr_lift_tx_element_t element[OAMR_LIFT_TX_MAX_ELEMENTS];
    oamr_lift_tx_done_t done[OAMR_LIFT_TX_DONE_RING];
    uint32_t done_next;
    /* counters */
    uint32_t sent[3];             /* accepted, by class */
    uint32_t refused_reserved;    /* a GRANT or OTHER frame refused to keep the last element for the DENY */
    uint32_t refused_full;        /* a DENY that found no free element (after the superseded GRANTs were cancelled) */
    uint32_t errors;
    uint32_t cancel_requests;     /* elements for which a cancel was requested */
    uint32_t grants_cancelled;    /* GRANTs that never went out */
    uint32_t cancel_lost_race;    /* a cancel was requested, the frame was transmitted all the same */
    uint32_t transmitted;         /* all tracked elements seen transmitted */
    uint32_t unknown_completions; /* an element that is no longer pending with neither TXBTO nor TXBCF set */
} oamr_lift_tx_t;

/* reserve: elements that only a DENY may take (at least 1). false on bad arguments. */
bool oamr_lift_tx_init(oamr_lift_tx_t *t, const oamr_lift_tx_hw_t *hw, void *ctx, uint32_t reserve);

/* Queue a frame. token is the caller's identity of it (unique per frame): it is what oamr_lift_tx_status() is asked about. false = not accepted (reserved, full, error). */
bool oamr_lift_tx_send(oamr_lift_tx_t *t, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint32_t token);

/* Read the outcome of the tracked elements. */
void oamr_lift_tx_poll(oamr_lift_tx_t *t);

/* Request the cancellation of every GRANT that is still pending; returns how many were requested. */
uint32_t oamr_lift_tx_cancel_grants(oamr_lift_tx_t *t);

/* PENDING while the element of token is waiting for the bus; TRANSMITTED or NOT_SENT once it is settled; NOT_SENT for a token that is not known (the ring of outcomes holds
 * the last OAMR_LIFT_TX_DONE_RING settled frames). */
oamr_lift_tx_status_t oamr_lift_tx_status(oamr_lift_tx_t *t, uint32_t token);

/* The same two operations with the signatures of the link's callbacks (oamr/lift_link.h); ctx is the oamr_lift_tx_t. */
bool oamr_lift_tx_send_cb(void *ctx, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint32_t token);
oamr_lift_tx_status_t oamr_lift_tx_status_cb(void *ctx, uint32_t token);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_TX_H */

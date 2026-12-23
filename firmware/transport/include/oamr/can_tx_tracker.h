/* SPDX-License-Identifier: MIT */
#ifndef OAMR_CAN_TX_TRACKER_H
#define OAMR_CAN_TX_TRACKER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The transmit side of a CAN port as the motion safety path needs it (independent firmware audit, 18 Dec, finding H2).
 *
 * The defect: a velocity target accepted into the hardware transmit FIFO can still go out after the decision to stop, ahead of the stop traffic, because the FIFO is
 * strictly in order and a frame that is requested stays requested; "accepted by the controller" (and the time the supervisor records as first_frame_us) is the
 * ENQUEUE, not the delivery; a full FIFO refuses the first stop frame. A frame that is already on the wire cannot be recalled.
 *
 * What this module does, on top of the controller's registers (TXBRP request pending, TXBTO transmission occurred, TXBCF cancellation finished, TXBCR cancel):
 *   - every frame is of a CLASS: TARGET (a non-zero velocity RPDO), ZERO (a ROUTINE all-zero velocity RPDO: the cyclic zero of a disabled drive), STOP_ZERO (the zero RPDO of a stop,
 *     marked by the caller), CONTROL (a STOP controlword: 6040h written with 0x0000, disable voltage, or 0x0002, quick stop), COMMAND (any other controlword: the enable sequence and
 *     the fault reset) or OTHER (everything else);
 *   - ROOM is reserved for ACTUAL stop commands (independent firmware audit, 19 Dec spot-check, finding H2): a TARGET is accepted only while more than reserve_target elements are
 *     free; an OTHER or COMMAND frame and a routine ZERO only while more than reserve_other are free; only CONTROL and STOP_ZERO may use the last element. A routine zero that finds a zero
 *     frame already waiting is COALESCED into it (counted, no element used), so that cyclic zeros can never fill the FIFO; a STOP_ZERO is coalesced only into a waiting STOP_ZERO.
 *     A refusal is counted (reserved or full) and returned, never hidden;
 *   - the elements of pending TARGETs are tracked by their buffer index; oamr_can_tx_cancel_targets() requests the cancellation of every pending TARGET (the obsolete
 *     targets of a motion that was just inhibited). It is called before a CONTROL or ZERO frame is queued, and by the board whenever the supervisor withdraws the permit. Before a
 *     CONTROL frame every pending COMMAND is cancelled too: no command queued earlier drains after a stop controlword (commands_cancelled);
 *   - the outcome of each tracked element is read from the controller: transmitted (TXBTO), cancelled (TXBCF), or - for a cancel that lost the race to the bus - transmitted
 *     although a cancel was requested (counted: cancel_lost_race). Only a cancel request on an element that is not yet on the wire succeeds;
 *   - for the stop traffic (CONTROL and ZERO) the REQUEST time (the enqueue) and the BUS time (the poll that saw the element transmitted: the resolution is one main-loop
 *     pass) are kept apart, so that "the first frame" can be quoted as a request, as a transmission, and (by the supervisor) as a confirmation by the drive.
 * The truth of the order and of the 50 ms deadline of Y32 is the bus: first power-up item 52.
 */
typedef enum {
    OAMR_CAN_TX_CLASS_NONE = 0,
    OAMR_CAN_TX_CLASS_TARGET,  /* a velocity RPDO with a non-zero target */
    OAMR_CAN_TX_CLASS_ZERO,    /* a velocity RPDO with all targets zero: the ROUTINE zero (the classifier gives this; the caller marks the zero of a stop as STOP_ZERO) */
    OAMR_CAN_TX_CLASS_CONTROL, /* a STOP controlword: the SDO download of 6040h with 0x0000 (disable voltage) or 0x0002 (quick stop) */
    OAMR_CAN_TX_CLASS_OTHER,
    OAMR_CAN_TX_CLASS_STOP_ZERO, /* the zero velocity RPDO that the supervisor sends as part of a stop */
    OAMR_CAN_TX_CLASS_COMMAND    /* a controlword that is not a stop: the enable sequence (0x0006, 0x0007, 0x000F) and the fault reset (0x0080) */
} oamr_can_tx_class_t;

typedef enum {
    OAMR_CAN_TX_SENT = 0,
    OAMR_CAN_TX_REFUSED_RESERVED, /* a TARGET, OTHER, COMMAND or routine ZERO frame while the reserved elements are all that is free */
    OAMR_CAN_TX_REFUSED_FULL,     /* no element free (after the obsolete targets were cancelled) */
    OAMR_CAN_TX_ERROR,
    OAMR_CAN_TX_COALESCED /* a zero frame that is already waiting serves this one: nothing was queued, *seq is the identity of the waiting frame */
} oamr_can_tx_result_t;

#define OAMR_CAN_TX_MAX_ELEMENTS 32u
#define OAMR_CAN_TX_DONE_RING 16u

typedef struct {
    uint32_t (*free_level)(void *ctx);                                  /* free elements of the transmit FIFO */
    bool (*add)(void *ctx, const void *frame, uint32_t *element_index); /* queue it; *element_index is the buffer index the controller used */
    uint32_t (*pending)(void *ctx);                                     /* TXBRP: bit i = element i is requested and not finished */
    uint32_t (*occurred)(void *ctx);                                    /* TXBTO: bit i = element i was transmitted */
    uint32_t (*cancelled)(void *ctx);                                   /* TXBCF: bit i = the cancellation of element i finished */
    void (*cancel)(void *ctx, uint32_t mask);                           /* TXBCR */
} oamr_can_tx_hw_t;

typedef struct {
    uint64_t request_us;
    uint64_t accept_us; /* the clock read right after the controller took the frame (the acceptance boundary) */
    uint64_t bus_us;    /* 0 = not seen transmitted */
    uint32_t id;
    uint32_t seq;       /* the identity of the request (oamr_can_tx_send_ex) */
    oamr_can_tx_class_t cls;
    bool ordered;       /* bus_us was read by the fence of the receive path: every frame received before the transmission is stamped at or before it */
} oamr_can_tx_done_t;

/* What became of one request, by its identity (stop-class frames only: the others are not kept after their completion). */
typedef enum {
    OAMR_CAN_TX_OUTCOME_PENDING = 0,         /* queued and not finished, or not finished as far as the last poll saw */
    OAMR_CAN_TX_OUTCOME_TRANSMITTED,         /* the controller reported it transmitted; *bus_us is the poll that saw it (an upper bound of the transmission) */
    OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED      /* cancelled, finished with no flag, or the evidence is gone: no claim is made that it went out */
} oamr_can_tx_outcome_t;

typedef struct {
    oamr_can_tx_class_t cls;
    uint32_t id;
    uint32_t seq;
    uint64_t request_us;
    uint64_t accept_us;
    bool cancel_requested;
} oamr_can_tx_element_t;

typedef struct {
    oamr_can_tx_hw_t hw;
    void *ctx;
    uint32_t reserve_target;
    uint32_t reserve_other;
    uint64_t (*clock)(void *ctx); /* optional, see oamr_can_tx_set_time_source */
    uint64_t (*fence)(void *ctx);
    uint32_t tracked;
    oamr_can_tx_element_t element[OAMR_CAN_TX_MAX_ELEMENTS];
    oamr_can_tx_done_t done[OAMR_CAN_TX_DONE_RING];
    uint32_t done_next;
    uint32_t next_seq; /* the identity of the next accepted request (never 0) */
    /* counters */
    uint32_t sent[7];                 /* by class */
    uint32_t coalesced;               /* zero frames that a waiting zero frame served */
    uint32_t retired_before_reuse;    /* elements whose completion was accounted at the moment the controller reused their buffer */
    uint32_t refused_reserved;        /* TARGET and OTHER refused to keep the room for the stop */
    uint32_t refused_full;            /* a stop-class frame that found no free element */
    uint32_t errors;
    uint32_t cancel_requests;         /* elements for which a cancel was requested */
    uint32_t targets_cancelled;       /* targets that never went out */
    uint32_t commands_cancelled;      /* commands that never went out (cancelled before a stop controlword) */
    uint32_t cancel_lost_race;        /* a cancel was requested, the frame was transmitted all the same */
    uint32_t transmitted;             /* all tracked elements seen transmitted */
    uint32_t unknown_completions;     /* an element that is no longer pending with neither TXBTO nor TXBCF set */
} oamr_can_tx_t;

/* reserve_target and reserve_other: elements kept free for the stop traffic (reserve_target >= reserve_other >= 1 is the useful range). false on bad arguments. */
bool oamr_can_tx_init(oamr_can_tx_t *t, const oamr_can_tx_hw_t *hw, void *ctx, uint32_t reserve_target, uint32_t reserve_other);

/* The time source of the board (optional; a tracker without it keeps the old behaviour, which is what the CAN3 lift link uses):
 *   clock(ctx): the time on the timeline of the receive stamps, read when it is called. The acceptance time of a frame is read right after the controller took it.
 *   fence(ctx): called by the tracker AFTER it has read the completion flags of the controller. The board takes the receive path up to date (every frame that the controller holds is taken
 *               out of its FIFO and stamped now, the interrupts masked) and returns the time it read after that. The time of a transmission is that value: it is not earlier than the transmission
 *               (the flags were read before it), and every frame that the controller received before the call is stamped at or before it. A status frame that is stamped AFTER the time of a
 *               transmission was therefore received after the controller reported the transmission: an order that holds on one timebase (independent firmware audit, 19 Dec round-4 spot-check, H2).
 *               A transmission that was dated without a fence is a transmission whose order against the receive stamps is NOT known: oamr_can_tx_ordered_outcome() does not call it ordered. */
void oamr_can_tx_set_time_source(oamr_can_tx_t *t, uint64_t (*clock)(void *ctx), uint64_t (*fence)(void *ctx));

/* The class of a frame of the ZLAC drive path: node is the CANopen node id; data has dlc bytes (the velocity RPDO is 0x300 + node, the SDO request 0x600 + node). */
oamr_can_tx_class_t oamr_can_tx_classify_canopen(uint32_t id, uint8_t dlc, const uint8_t *data, uint8_t node);

oamr_can_tx_result_t oamr_can_tx_send(oamr_can_tx_t *t, const void *frame, uint32_t id, oamr_can_tx_class_t cls, uint64_t now_us);

/* The same, and the accepted frame gets an identity (*seq, never 0; 0 when the frame was not accepted): what became of THIS request is asked for with oamr_can_tx_outcome(). The time of a request is
 * not an identity: two frames of one pass have the same time. */
oamr_can_tx_result_t oamr_can_tx_send_ex(oamr_can_tx_t *t, const void *frame, uint32_t id, oamr_can_tx_class_t cls, uint64_t now_us, uint32_t *seq);

/* What became of the request seq: only a transmission that the controller reported for this very request is TRANSMITTED; a later frame of the same class never counts for it. */
oamr_can_tx_outcome_t oamr_can_tx_outcome(const oamr_can_tx_t *t, uint32_t seq, uint64_t *bus_us);

/* The same, for the evidence of a stop: TRANSMITTED only when the bus time was read by the fence (the order against the receive stamps is established). A transmission that the controller
 * reported but that was dated without the fence is returned as NOT_TRANSMITTED here, with *bus_us set (the time is known, the order is not): the stop is then not confirmed. */
oamr_can_tx_outcome_t oamr_can_tx_ordered_outcome(const oamr_can_tx_t *t, uint32_t seq, uint64_t *bus_us);

/* The acceptance time of the request seq (a tracked element or a kept completion): the clock read right after the controller took the frame, the request time when there is no clock; 0 when unknown. */
uint64_t oamr_can_tx_accept_time(const oamr_can_tx_t *t, uint32_t seq);

/* Read the outcome of the tracked elements. Call every main-loop pass. */
void oamr_can_tx_poll(oamr_can_tx_t *t, uint64_t now_us);

/* Request the cancellation of every pending TARGET; returns how many were requested. */
uint32_t oamr_can_tx_cancel_targets(oamr_can_tx_t *t, uint64_t now_us);

/* The bus time of the stop-class frame requested at request_us (the poll that saw it transmitted); 0 when it is not (yet) known. */
uint64_t oamr_can_tx_bus_time_of(const oamr_can_tx_t *t, uint64_t request_us);

/* The bus time of the first stop-class frame that was requested at or after request_us (the supervisor's first_frame_us is the time of its pass, the tracker's request time is the clock read inside the send
 * of the same pass, never earlier); 0 when that frame has not been seen transmitted. The controller transmits in the order of the requests, so a later frame is never seen before an earlier one. */
uint64_t oamr_can_tx_first_bus_time_since(const oamr_can_tx_t *t, uint64_t request_us);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_CAN_TX_TRACKER_H */

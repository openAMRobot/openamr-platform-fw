/* SPDX-License-Identifier: MIT */
#ifndef BOARD_CAN_H
#define BOARD_CAN_H

#include "oamr/co_frame.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * FDCAN1 (the ZLAC8015D bus, 500 kbit/s, classic frames) as a frame interface for the drive core. FDCAN2 (the Daly BMS) is board_can2.h;
 * FDCAN3 is initialised by the generated code and never started: it stays silent.
 *
 *   transmit  board_can1_send() hands the frame to the controller's transmit FIFO (4 elements, FDCAN1.TxFifoQueueElmtsNbr: the
 *             bounded depth) and returns false when it is full or the bus is not started: success means acceptance by the
 *             controller, not a software queue. board_can1_tx_ready() says whether a frame would be accepted.
 *   receive   one hardware filter (classic mask on the node number, FDCAN1.StdFiltersNbr = 1), everything else rejected; the
 *             new-message interrupt copies each frame into a 16-frame software queue with the receive time from the 64-bit
 *             clock (board_clock_now_us, interrupt-safe); a full queue drops the frame and counts it. Only standard data frames
 *             enter the queue.
 *   state     the protocol status (bus-off, error-passive) and the error counters, read by board_can1_poll_state().
 */
typedef struct {
  uint32_t started;     /* 1 after a successful start */
  uint32_t rx_frames;   /* frames taken from the controller FIFO */
  uint32_t rx_queued;   /* frames put in the software queue */
  uint32_t rx_dropped;  /* queue full */
  uint32_t rx_rejected; /* extended, remote, malformed or longer than 8 bytes */
  uint32_t tx_ok;       /* frames accepted by the controller */
  uint32_t tx_full;     /* refused: transmit FIFO full */
  uint32_t tx_error;    /* refused: not started, bad frame or HAL error */
  uint32_t bus_off;     /* 1 while the controller is bus-off */
  uint32_t error_passive;
  uint32_t tx_error_counter;
  uint32_t rx_error_counter;
  uint32_t rx_malformed; /* elements rejected before any copy: an FD frame, a DLC above 8 or above the element (also counted in rx_rejected) */
} board_can_stats_t;

extern board_can_stats_t can1_stats;

/*
 * The transmit side of FDCAN1 (finding H2 of the independent firmware audit, 18 Dec): firmware/transport can_tx_tracker. Velocity targets are tracked by their FIFO element and
 * cancelled when the stop traffic starts or the permit is withdrawn; room is reserved in the 4-element FIFO for the controlword and the zero targets; the request time and the bus
 * time of the stop frames are kept apart. The record (symbol board_can_tx_record) is read by the debugger and the Renode tests; the layout is board_can_tx_rec_index_t.
 */
typedef enum {
  BOARD_CAN_TX_REC_SENT_TARGET = 0,
  BOARD_CAN_TX_REC_SENT_ZERO = 1,
  BOARD_CAN_TX_REC_SENT_CONTROL = 2,
  BOARD_CAN_TX_REC_SENT_OTHER = 3,
  BOARD_CAN_TX_REC_REFUSED_RESERVED = 4,
  BOARD_CAN_TX_REC_REFUSED_FULL = 5,
  BOARD_CAN_TX_REC_ERRORS = 6,
  BOARD_CAN_TX_REC_CANCEL_REQUESTS = 7,
  BOARD_CAN_TX_REC_TARGETS_CANCELLED = 8,
  BOARD_CAN_TX_REC_CANCEL_LOST_RACE = 9,
  BOARD_CAN_TX_REC_TRANSMITTED = 10,
  BOARD_CAN_TX_REC_UNKNOWN_COMPLETIONS = 11,
  BOARD_CAN_TX_REC_RESERVE_TARGET = 12,
  BOARD_CAN_TX_REC_RESERVE_OTHER = 13,
  BOARD_CAN_TX_REC_LAST_STOP_REQUEST_US_LO = 14, /* the request time (the enqueue) of the last CONTROL or ZERO frame */
  BOARD_CAN_TX_REC_LAST_STOP_REQUEST_US_HI = 15,
  BOARD_CAN_TX_REC_LAST_STOP_BUS_US_LO = 16,     /* the poll that saw that frame transmitted (0 = not seen yet); one main-loop pass of resolution */
  BOARD_CAN_TX_REC_LAST_STOP_BUS_US_HI = 17,
  BOARD_CAN_TX_REC_SENT_STOP_ZERO = 18,          /* the zero velocity frames of a stop (the routine cyclic zeros are SENT_ZERO) */
  BOARD_CAN_TX_REC_COALESCED = 19,               /* zero frames served by a zero frame that was already waiting: no element used */
  BOARD_CAN_TX_REC_RETIRED_BEFORE_REUSE = 20,    /* elements accounted at the moment the controller reused their buffer */
  BOARD_CAN_TX_REC_SENT_COMMAND = 21,            /* the controlwords that are not a stop: the enable sequence and the fault reset */
  BOARD_CAN_TX_REC_COMMANDS_CANCELLED = 22,      /* commands cancelled before a stop controlword: none drains after it */
  BOARD_CAN_TX_REC_WORDS = 23
} board_can_tx_rec_index_t;
extern volatile uint32_t board_can_tx_record[BOARD_CAN_TX_REC_WORDS];

/* Request the cancellation of the velocity targets that are still queued (the permit was withdrawn). Main loop only. */
void board_can1_cancel_obsolete_targets(void);
/* The zero velocity frame that is sent while this is true is the supervisor's, part of a stop (STOP_ZERO: it may use the last element); every other zero frame is the routine one of a disabled
 * drive (coalesced, and it leaves the last element to a stop). Main loop only. */
void board_can1_mark_stop_zero(bool marked);

/* The acceptance time of the frame that served the last request that the controller accepted: the clock read right after it took the frame (the acceptance boundary, not the time of the pass that asked). 0 before the first. */
uint64_t board_can1_last_accept_us(void);

/* What became of the request seq (the identity board_can1_send_ex returned): the tracker is polled first. bus_us is the poll that saw THAT request transmitted (an upper bound). */
typedef enum {
  BOARD_CAN1_TX_PENDING = 0,
  BOARD_CAN1_TX_DONE = 1,
  BOARD_CAN1_TX_LOST = 2
} board_can1_tx_t;
board_can1_tx_t board_can1_tx_outcome(uint32_t seq, uint64_t *bus_us);
/* DONE means: the controller reported THAT request transmitted AND *bus_us was read after the completion flags with the receive FIFO taken up to date in the same masked step (the fence of the
 * tracker, board_can.c). Every frame that the controller received before the transmission is then stamped by the receive path at or before *bus_us, so a status frame stamped after it came after.
 * A transmission whose order cannot be established is LOST here: the stop is not confirmed (independent firmware audit, 19 Dec round-4 spot-check, finding H2). */

/* Configure the acceptance filter, enable the receive interrupt, start the controller. false on a HAL error. */
bool board_can1_start(void);

bool board_can1_send(void *ctx, const oamr_co_frame_t *frame);
/* The same, and the accepted frame gets an identity (*seq, never 0; 0 when it was not accepted). */
bool board_can1_send_ex(const oamr_co_frame_t *frame, uint32_t *seq);
bool board_can1_tx_ready(void *ctx);

/* Oldest queued frame and its receive time; false when the queue is empty. Main loop only. */
bool board_can1_pop(oamr_co_frame_t *frame, uint64_t *rx_us);

/* Refresh bus_off, error_passive and the error counters of can1_stats. Main loop only. */
void board_can1_poll_state(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CAN_H */

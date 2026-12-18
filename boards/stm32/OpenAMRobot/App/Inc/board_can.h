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

/* Configure the acceptance filter, enable the receive interrupt, start the controller. false on a HAL error. */
bool board_can1_start(void);

bool board_can1_send(void *ctx, const oamr_co_frame_t *frame);
bool board_can1_tx_ready(void *ctx);

/* Oldest queued frame and its receive time; false when the queue is empty. Main loop only. */
bool board_can1_pop(oamr_co_frame_t *frame, uint64_t *rx_us);

/* Refresh bus_off, error_passive and the error counters of can1_stats. Main loop only. */
void board_can1_poll_state(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CAN_H */

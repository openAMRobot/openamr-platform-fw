/* SPDX-License-Identifier: MIT */
#ifndef BOARD_CAN3_H
#define BOARD_CAN3_H

#include "board_can.h"
#include "oamr/co_frame.h"
#include "oamr/can_tx_tracker.h"
#include "oamr/lift_tx.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * FDCAN3 (the CTL-017 lift bus, 500 kbit/s, classic frames) as a frame interface for the lift link (lane H, Phase 3). Same shape as the
 * FDCAN1 port in board_can.h, the same counters (board_can_stats_t):
 *
 *   transmit  board_can3_send_class() hands the frame to the controller's transmit FIFO (4 elements, FDCAN3.TxFifoQueueElmtsNbr) and returns false
 *             when no element is free, when only the one kept for a deny is free (heartbeat, NMT and a grant never take it), or when the bus is not started:
 *             success means ACCEPTANCE by the controller, not delivery. A permit frame cancels the grants that are still pending; board_can3_tx_status() says whether
 *             the controller reported the transmission (TXBTO), the cancellation, or that the frame is still waiting (oamr/lift_tx.h; finding H3 of the independent
 *             firmware audit, 19 Dec spot-check).
 *   receive   one hardware filter (classic mask on the node number 0x10, FDCAN3.StdFiltersNbr = 1), everything else rejected; the new-message
 *             interrupt (FDCAN3_IT0, RX FIFO 0) copies each frame into a 16-frame software queue with the receive time from the 64-bit clock
 *             (board_clock_now_us, interrupt-safe); a full queue drops the frame and counts it. Only standard data frames enter the queue.
 *   state     bus-off, error-passive and the error counters, read by board_can3_poll_state().
 *
 * FDCAN1 and FDCAN2 are not touched by this port. The HAL's one RX FIFO 0 callback is in board_can.c; it passes the FDCAN3 events to
 * board_can3_rx_fifo0() (the only change of that file in this phase).
 */
extern board_can_stats_t can3_stats;

/* Configure the acceptance filter, enable the receive interrupt, start the controller. false on a HAL error. */
bool board_can3_start(void);

bool board_can3_send_class(void *ctx, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint64_t now_us, uint32_t *token);
oamr_lift_tx_status_t board_can3_tx_status(void *ctx, uint32_t token, uint64_t now_us);

/* The tracker of firmware/transport (the same module as FDCAN1's), for the record of the module (read only). */
const oamr_can_tx_t *board_can3_tx(void);

/* Oldest queued frame and its receive time; false when the queue is empty. Main loop only. */
bool board_can3_pop(oamr_co_frame_t *frame, uint64_t *rx_us);

/* Refresh bus_off, error_passive and the error counters of can3_stats. Main loop only. */
void board_can3_poll_state(void);

/* Called by HAL_FDCAN_RxFifo0Callback for the FDCAN3 handle (an FDCAN_HandleTypeDef pointer; the header does not include the HAL). Interrupt
 * context. */
void board_can3_rx_fifo0(void *hfdcan, uint32_t rx_fifo0_its);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CAN3_H */

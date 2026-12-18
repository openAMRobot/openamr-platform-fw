/* SPDX-License-Identifier: MIT */
#ifndef BOARD_CAN2_H
#define BOARD_CAN2_H

#include "board_can.h"
#include "oamr/can_frame.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * FDCAN2 (the Daly BMS bus, 250 kbit/s, classic frames, 29-bit identifiers), the same pattern as FDCAN1 in board_can.h. FDCAN3 stays
 * initialised and never started: it is silent.
 *
 *   transmit  board_can2_send() hands the frame to the controller's transmit FIFO (8 elements, FDCAN2.TxFifoQueueElmtsNbr) and returns false
 *             when it is full or the bus is not started. board_can2_tx_idle() is true when every element is free, that is, when the previous
 *             frame has left the controller: the BMS poll sends only then, so that a missing BMS (no acknowledge, endless automatic
 *             retransmission) never fills the queue.
 *   receive   one hardware filter (classic mask, FDCAN2.ExtFiltersNbr = 1): extended identifiers 0x04 | any data ID | 0x80 | board number
 *             (OAMR_BMS_BOARD_NUMBER); everything else is rejected, remote frames too. The new-message interrupt copies each frame into a
 *             16-frame software queue with the receive time from the 64-bit clock (board_clock_now_us, interrupt-safe); a full queue drops the
 *             frame and counts it. Only extended data frames enter the queue.
 *   state     the protocol status (bus-off, error-passive) and the error counters, read by board_can2_poll_state(). There is no automatic
 *             recovery from bus-off: the BMS goes stale, FW-6 inhibits motion, and the counters say why (open item, docs/hardware/stm32h723/daly-bms-can.md).
 */
extern board_can_stats_t can2_stats;

/* Configure the acceptance filter, enable the receive interrupt, start the controller. false on a HAL error. */
bool board_can2_start(void);

bool board_can2_send(const oamr_can_frame_t *frame);

/* Started and not bus-off. */
bool board_can2_healthy(void);

/* Every transmit FIFO element is free. */
bool board_can2_tx_idle(void);

/* Oldest queued frame and its receive time; false when the queue is empty. Main loop only. */
bool board_can2_pop(oamr_can_frame_t *frame, uint64_t *rx_us);

/* Refresh bus_off, error_passive and the error counters of can2_stats. Main loop only. */
void board_can2_poll_state(void);

/* Called by HAL_FDCAN_RxFifo0Callback (board_can.c) for FDCAN2 in the interrupt. */
void board_can2_rx_fifo0_irq(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CAN2_H */

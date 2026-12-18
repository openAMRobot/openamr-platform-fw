/* SPDX-License-Identifier: MIT */
#ifndef BOARD_FDCAN_RX_H
#define BOARD_FDCAN_RX_H

#include "oamr/fdcan_rx.h"
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  BOARD_FDCAN_RX_EMPTY = 0, /* nothing in the FIFO */
  BOARD_FDCAN_RX_FRAME,     /* *frame holds a valid classic frame with 0 to 8 data bytes */
  BOARD_FDCAN_RX_REJECTED   /* a malformed element (an FD frame, or a DLC above 8 or above the element): acknowledged, nothing copied, *frame has the header only */
} board_fdcan_rx_result_t;

/*
 * Take the oldest element out of Rx FIFO 0 of the controller WITHOUT the vendor HAL's payload copy (HAL_FDCAN_GetRxMessage copies DLCtoBytes[DLC] bytes, up to 64, into the caller's
 * buffer and out of an element sized for 8: independent firmware audit, 18 Dec, finding H6). The element is validated by oamr_fdcan_rx_decode() against the configured element size
 * (hfdcan->Init.RxFifo0ElmtSize words) and the 8-byte destination BEFORE any payload byte is copied; the element is acknowledged (RXF0A) whether it was valid or not, so a bad element
 * never blocks the FIFO. Interrupt context or the main loop, one caller per controller.
 */
board_fdcan_rx_result_t board_fdcan_rx_fifo0_pop(FDCAN_HandleTypeDef *hfdcan, oamr_fdcan_rx_frame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_FDCAN_RX_H */

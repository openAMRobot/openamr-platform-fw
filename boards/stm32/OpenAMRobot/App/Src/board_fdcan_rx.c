/* SPDX-License-Identifier: MIT */
#include "board_fdcan_rx.h"

/* The element address and index are those of HAL_FDCAN_GetRxMessage (stm32h7xx_hal_fdcan.c, FIFO 0 branch), without its payload copy.
 *
 * The receive FIFOs are in BLOCKING mode (the reset default; nothing in the firmware selects the overwrite mode, and tests/host/base_io/test_ioc_contract.c checks that): a
 * frame that finds the FIFO full is lost and counted by the controller, nothing unread is overwritten. The overwrite branch below is kept as the HAL has it, with ONE correction
 * (independent firmware audit, 19 Dec spot-check, finding H6): the HAL wraps the index with "& size", which at a size of 16 can select index 16; the wrap is a modulo of the size here.
 * It is dormant. Do not enable the overwrite mode before the pop and acknowledge path has a test for it. */
board_fdcan_rx_result_t board_fdcan_rx_fifo0_pop(FDCAN_HandleTypeDef *hfdcan, oamr_fdcan_rx_frame_t *frame)
{
  uint32_t get_index;
  const volatile uint32_t *element;
  oamr_fdcan_rx_status_t status;

  if (hfdcan == NULL || frame == NULL)
  {
    return BOARD_FDCAN_RX_EMPTY;
  }
  if ((hfdcan->Instance->RXF0C & FDCAN_RXF0C_F0S) == 0U || (hfdcan->Instance->RXF0S & FDCAN_RXF0S_F0FL) == 0U)
  {
    return BOARD_FDCAN_RX_EMPTY; /* no FIFO 0 allocated, or empty */
  }
  get_index = (hfdcan->Instance->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
  if (((hfdcan->Instance->RXF0S & FDCAN_RXF0S_F0F) >> FDCAN_RXF0S_F0F_Pos) == 1U &&
      ((hfdcan->Instance->RXF0C & FDCAN_RXF0C_F0OM) >> FDCAN_RXF0C_F0OM_Pos) == FDCAN_RX_FIFO_OVERWRITE)
  {
    get_index = (get_index + 1U) % ((hfdcan->Instance->RXF0C & FDCAN_RXF0C_F0S) >> FDCAN_RXF0C_F0S_Pos); /* overwrite mode: the oldest element was discarded (the size is not 0: checked above) */
  }
  element = (const volatile uint32_t *)(hfdcan->msgRam.RxFIFO0SA + (get_index * hfdcan->Init.RxFifo0ElmtSize * 4U));
  status = oamr_fdcan_rx_decode(element, hfdcan->Init.RxFifo0ElmtSize, frame);
  hfdcan->Instance->RXF0A = get_index; /* acknowledge, valid or not */
  return (status == OAMR_FDCAN_RX_OK) ? BOARD_FDCAN_RX_FRAME : BOARD_FDCAN_RX_REJECTED;
}

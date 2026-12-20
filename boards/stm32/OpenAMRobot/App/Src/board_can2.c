/* SPDX-License-Identifier: MIT */
#include "board_can2.h"
#include "board_fdcan_rx.h"

#include "board_clock.h"
#include "main.h"
#include "oamr_bms_config.h"

#include <string.h>

extern FDCAN_HandleTypeDef hfdcan2;

typedef struct
{
  oamr_can_frame_t frame;
  uint64_t rx_us;
} rx_slot_t;

#define RX_MASK (OAMR_CAN2_RX_QUEUE_DEPTH - 1U)

static rx_slot_t rxq[OAMR_CAN2_RX_QUEUE_DEPTH];
static volatile uint32_t rx_head; /* written by the interrupt */
static volatile uint32_t rx_tail; /* written by the main loop */

board_can_stats_t can2_stats;

bool board_can2_start(void)
{
  FDCAN_FilterTypeDef filter;

  (void)memset(&filter, 0, sizeof(filter));
  filter.IdType = FDCAN_EXTENDED_ID;
  filter.FilterIndex = 0U;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = OAMR_CAN2_FILTER_ID;
  filter.FilterID2 = OAMR_CAN2_FILTER_MASK;
  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &filter) != HAL_OK)
  {
    return false;
  }
  /* Whatever the filter does not accept is rejected, remote frames too. */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    return false;
  }
  /* The shared pop helper (board_fdcan_rx.c) is qualified in blocking mode only (independent firmware audit, 19 Dec spot-check, finding H6, question 4): checked before the notification
   * and the start, as for FDCAN1 and FDCAN3; a controller that is not in blocking mode does not start (the BMS path reports init_fault 3, the BMS is never heard, motion is inhibited). */
  if (((hfdcan2.Instance->RXF0C & FDCAN_RXF0C_F0OM) >> FDCAN_RXF0C_F0OM_Pos) != FDCAN_RX_FIFO_BLOCKING)
  {
    return false;
  }
  if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
  {
    return false;
  }
  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
    return false;
  }
  can2_stats.started = 1U;
  return true;
}

void board_can2_rx_fifo0_irq(void)
{
  oamr_fdcan_rx_frame_t element;
  uint64_t now_us = 0U;

  (void)board_clock_now_us(&now_us); /* interrupt-safe: the update runs with interrupts masked */
  for (;;)
  {
    uint32_t next;
    const board_fdcan_rx_result_t result = board_fdcan_rx_fifo0_pop(&hfdcan2, &element);

    if (result == BOARD_FDCAN_RX_EMPTY)
    {
      break;
    }
    can2_stats.rx_frames++;
    if (result == BOARD_FDCAN_RX_REJECTED)
    {
      can2_stats.rx_malformed++; /* checked and acknowledged before any copy (finding H6) */
      can2_stats.rx_rejected++;
      continue;
    }
    if (!element.extended || element.remote)
    {
      can2_stats.rx_rejected++;
      continue;
    }
    next = (rx_head + 1U) & RX_MASK;
    if (next == rx_tail)
    {
      can2_stats.rx_dropped++;
      continue;
    }
    (void)memset(&rxq[rx_head].frame, 0, sizeof(rxq[rx_head].frame));
    rxq[rx_head].frame.id = element.id;
    rxq[rx_head].frame.id_type = OAMR_CAN_ID_EXTENDED;
    rxq[rx_head].frame.dlc = element.dlc;
    rxq[rx_head].frame.timestamp_us = now_us;
    (void)memcpy(rxq[rx_head].frame.data, element.data, element.dlc);
    rxq[rx_head].rx_us = now_us;
    __DMB();
    rx_head = next;
    can2_stats.rx_queued++;
  }
}

bool board_can2_pop(oamr_can_frame_t *frame, uint64_t *rx_us)
{
  if (rx_tail == rx_head)
  {
    return false;
  }
  *frame = rxq[rx_tail].frame;
  *rx_us = rxq[rx_tail].rx_us;
  __DMB();
  rx_tail = (rx_tail + 1U) & RX_MASK;
  return true;
}

bool board_can2_healthy(void)
{
  return can2_stats.started != 0U && can2_stats.bus_off == 0U;
}

bool board_can2_tx_idle(void)
{
  return board_can2_healthy() && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == hfdcan2.Init.TxFifoQueueElmtsNbr;
}

bool board_can2_send(const oamr_can_frame_t *frame)
{
  FDCAN_TxHeaderTypeDef header;
  uint8_t data[8];

  if (can2_stats.started == 0U || frame == NULL || frame->id_type != OAMR_CAN_ID_EXTENDED || frame->dlc > 8U ||
      frame->id > OAMR_CAN_EXTENDED_ID_MAX)
  {
    can2_stats.tx_error++;
    return false;
  }
  if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0U)
  {
    can2_stats.tx_full++;
    return false;
  }
  (void)memset(&header, 0, sizeof(header));
  (void)memcpy(data, frame->data, sizeof(data));
  header.Identifier = frame->id;
  header.IdType = FDCAN_EXTENDED_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = frame->dlc;
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = FDCAN_BRS_OFF;
  header.FDFormat = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  header.MessageMarker = 0U;
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &header, data) != HAL_OK)
  {
    can2_stats.tx_error++;
    return false;
  }
  can2_stats.tx_ok++;
  return true;
}

void board_can2_poll_state(void)
{
  FDCAN_ProtocolStatusTypeDef status;
  FDCAN_ErrorCountersTypeDef counters;

  if (can2_stats.started == 0U)
  {
    return;
  }
  if (HAL_FDCAN_GetProtocolStatus(&hfdcan2, &status) == HAL_OK)
  {
    can2_stats.bus_off = (status.BusOff != 0U) ? 1U : 0U;
    can2_stats.error_passive = (status.ErrorPassive != 0U) ? 1U : 0U;
  }
  if (HAL_FDCAN_GetErrorCounters(&hfdcan2, &counters) == HAL_OK)
  {
    can2_stats.tx_error_counter = counters.TxErrorCnt;
    can2_stats.rx_error_counter = counters.RxErrorCnt;
  }
}

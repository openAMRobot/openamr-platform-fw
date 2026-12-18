/* SPDX-License-Identifier: MIT */
#include "board_can.h"
#include "board_fdcan_rx.h"

#include "board_can2.h"
#include "board_can3.h"
#include "board_clock.h"
#include "main.h"
#include "oamr_drive_config.h"

#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan3;
extern FDCAN_HandleTypeDef hfdcan2;

typedef struct
{
  oamr_co_frame_t frame;
  uint64_t rx_us;
} rx_slot_t;

#define RX_MASK (OAMR_CAN1_RX_QUEUE_DEPTH - 1U)

static rx_slot_t rxq[OAMR_CAN1_RX_QUEUE_DEPTH];
static volatile uint32_t rx_head; /* written by the interrupt */
static volatile uint32_t rx_tail; /* written by the main loop */

board_can_stats_t can1_stats;

bool board_can1_start(void)
{
  FDCAN_FilterTypeDef filter;

  (void)memset(&filter, 0, sizeof(filter));
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0U;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = OAMR_CAN1_FILTER_ID;
  filter.FilterID2 = OAMR_CAN1_FILTER_MASK;
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
  {
    return false;
  }
  /* Whatever the filter does not accept is rejected, remote frames too. */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    return false;
  }
  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
  {
    return false;
  }
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    return false;
  }
  can1_stats.started = 1U;
  return true;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  oamr_fdcan_rx_frame_t element;
  uint64_t now_us = 0U;

  if (hfdcan == &hfdcan3)
  {
    board_can3_rx_fifo0(hfdcan, RxFifo0ITs); /* the lift bus (lane H, Phase 3): its own queue */
    return;
  }
  if (hfdcan == &hfdcan2)
  {
    /* The Daly BMS bus has its own queue and statistics (board_can2.c); this is the one strong override of the HAL's weak callback. */
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
    {
      board_can2_rx_fifo0_irq();
    }
    return;
  }
  if (hfdcan != &hfdcan1 || (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
  {
    return;
  }
  (void)board_clock_now_us(&now_us); /* interrupt-safe: the update runs with interrupts masked */
  for (;;)
  {
    uint32_t next;
    const board_fdcan_rx_result_t result = board_fdcan_rx_fifo0_pop(hfdcan, &element);

    if (result == BOARD_FDCAN_RX_EMPTY)
    {
      break;
    }
    can1_stats.rx_frames++;
    if (result == BOARD_FDCAN_RX_REJECTED)
    {
      can1_stats.rx_malformed++; /* checked and acknowledged before any copy (finding H6) */
      can1_stats.rx_rejected++;
      continue;
    }
    if (element.extended || element.remote)
    {
      can1_stats.rx_rejected++;
      continue;
    }
    next = (rx_head + 1U) & RX_MASK;
    if (next == rx_tail)
    {
      can1_stats.rx_dropped++;
      continue;
    }
    (void)memset(&rxq[rx_head].frame, 0, sizeof(rxq[rx_head].frame));
    rxq[rx_head].frame.id = element.id;
    rxq[rx_head].frame.dlc = element.dlc;
    (void)memcpy(rxq[rx_head].frame.data, element.data, element.dlc);
    rxq[rx_head].rx_us = now_us;
    __DMB();
    rx_head = next;
    can1_stats.rx_queued++;
  }
}

bool board_can1_pop(oamr_co_frame_t *frame, uint64_t *rx_us)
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

bool board_can1_tx_ready(void *ctx)
{
  (void)ctx;
  return can1_stats.started != 0U && can1_stats.bus_off == 0U && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U;
}

bool board_can1_send(void *ctx, const oamr_co_frame_t *frame)
{
  FDCAN_TxHeaderTypeDef header;
  uint8_t data[8];

  (void)ctx;
  if (can1_stats.started == 0U || frame == NULL || frame->extended || frame->dlc > 8U)
  {
    can1_stats.tx_error++;
    return false;
  }
  if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)
  {
    can1_stats.tx_full++;
    return false;
  }
  (void)memset(&header, 0, sizeof(header));
  (void)memcpy(data, frame->data, sizeof(data));
  header.Identifier = frame->id;
  header.IdType = FDCAN_STANDARD_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = frame->dlc;
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = FDCAN_BRS_OFF;
  header.FDFormat = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  header.MessageMarker = 0U;
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data) != HAL_OK)
  {
    can1_stats.tx_error++;
    return false;
  }
  can1_stats.tx_ok++;
  return true;
}

void board_can1_poll_state(void)
{
  FDCAN_ProtocolStatusTypeDef status;
  FDCAN_ErrorCountersTypeDef counters;

  if (can1_stats.started == 0U)
  {
    return;
  }
  if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &status) == HAL_OK)
  {
    can1_stats.bus_off = (status.BusOff != 0U) ? 1U : 0U;
    can1_stats.error_passive = (status.ErrorPassive != 0U) ? 1U : 0U;
  }
  if (HAL_FDCAN_GetErrorCounters(&hfdcan1, &counters) == HAL_OK)
  {
    can1_stats.tx_error_counter = counters.TxErrorCnt;
    can1_stats.rx_error_counter = counters.RxErrorCnt;
  }
}

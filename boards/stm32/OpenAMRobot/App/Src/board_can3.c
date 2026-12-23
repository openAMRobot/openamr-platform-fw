/* SPDX-License-Identifier: MIT */
#include "board_can3.h"

#include "board_clock.h"
#include "board_fdcan_rx.h"
#include "oamr/can_tx_tracker.h"
#include "oamr/lift_tx.h"
#include "main.h"
#include "oamr_lift_config.h"

#include <string.h>

extern FDCAN_HandleTypeDef hfdcan3;

typedef struct
{
  oamr_co_frame_t frame;
  uint64_t rx_us;
} rx_slot_t;

#define RX_MASK (OAMR_CAN3_RX_QUEUE_DEPTH - 1U)

static rx_slot_t rxq[OAMR_CAN3_RX_QUEUE_DEPTH];
static volatile uint32_t rx_head; /* written by the interrupt */
static volatile uint32_t rx_tail; /* written by the main loop */

board_can_stats_t can3_stats;

static uint32_t tx_hw_free(void *ctx);
static bool tx_hw_add(void *ctx, const void *frame_in, uint32_t *element);
static uint32_t tx_hw_pending(void *ctx);
static uint32_t tx_hw_occurred(void *ctx);
static uint32_t tx_hw_cancelled(void *ctx);
static void tx_hw_cancel(void *ctx, uint32_t mask);
static oamr_can_tx_t can3_tx; /* the tracker of firmware/transport (finding H2), the same one as FDCAN1: the lift link's frames are mapped onto it by oamr/lift_tx.h */
static bool can3_tx_ready;

bool board_can3_start(void)
{
  FDCAN_FilterTypeDef filter;

  (void)memset(&filter, 0, sizeof(filter));
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0U;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = OAMR_CAN3_FILTER_ID;
  filter.FilterID2 = OAMR_CAN3_FILTER_MASK;
  if (HAL_FDCAN_ConfigFilter(&hfdcan3, &filter) != HAL_OK)
  {
    return false;
  }
  /* Whatever the filter does not accept is rejected, remote frames too. */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    return false;
  }
  /* The shared pop helper (board_fdcan_rx.c) is checked in blocking mode, where the get index is the controller's own. The overwrite mode is not enabled anywhere and
   * must not be: the copied HAL branch for it wraps with the FIFO size as a mask, not modulo it (independent firmware audit, 19 Dec spot-check, finding H6). */
  if (((hfdcan3.Instance->RXF0C & FDCAN_RXF0C_F0OM) >> FDCAN_RXF0C_F0OM_Pos) != FDCAN_RX_FIFO_BLOCKING)
  {
    return false;
  }
  if (HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
  {
    return false;
  }
  if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
  {
    return false;
  }
  {
    oamr_can_tx_hw_t hw;

    hw.free_level = tx_hw_free;
    hw.add = tx_hw_add;
    hw.pending = tx_hw_pending;
    hw.occurred = tx_hw_occurred;
    hw.cancelled = tx_hw_cancelled;
    hw.cancel = tx_hw_cancel;
    can3_tx_ready = oamr_can_tx_init(&can3_tx, &hw, NULL, 1U, 1U); /* the last of the 4 elements is for a deny (a stop-class frame of the tracker); a grant and a heartbeat need more than one free */
  }
  can3_stats.started = 1U;
  return can3_tx_ready;
}

void board_can3_rx_fifo0(void *handle, uint32_t rx_fifo0_its)
{
  FDCAN_HandleTypeDef *hfdcan = (FDCAN_HandleTypeDef *)handle;
  oamr_fdcan_rx_frame_t element;
  uint64_t now_us = 0U;

  if (hfdcan != &hfdcan3 || (rx_fifo0_its & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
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
    can3_stats.rx_frames++;
    if (result == BOARD_FDCAN_RX_REJECTED)
    {
      /* An FD frame, or a DLC above 8 or above the configured element: checked and acknowledged BEFORE any byte was copied (finding H6 of the independent firmware
       * audit, 18 Dec; the same helper as CAN1 and CAN2). */
      can3_stats.rx_malformed++;
      can3_stats.rx_rejected++;
      continue;
    }
    if (element.extended || element.remote)
    {
      can3_stats.rx_rejected++;
      continue;
    }
    next = (rx_head + 1U) & RX_MASK;
    if (next == rx_tail)
    {
      can3_stats.rx_dropped++;
      continue;
    }
    (void)memset(&rxq[rx_head].frame, 0, sizeof(rxq[rx_head].frame));
    rxq[rx_head].frame.id = element.id;
    rxq[rx_head].frame.dlc = element.dlc;
    (void)memcpy(rxq[rx_head].frame.data, element.data, element.dlc);
    rxq[rx_head].rx_us = now_us;
    __DMB();
    rx_head = next;
    can3_stats.rx_queued++;
  }
}

bool board_can3_pop(oamr_co_frame_t *frame, uint64_t *rx_us)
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

/* ---- the transmit side: the transmit tracker of firmware/transport (the same module as FDCAN1; the lift link is mapped onto it by oamr/lift_tx.h) on the registers of FDCAN3 ------------------------------------------- */

static uint32_t tx_hw_free(void *ctx)
{
  (void)ctx;
  return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3);
}

static bool tx_hw_add(void *ctx, const void *frame_in, uint32_t *element)
{
  const oamr_co_frame_t *frame = (const oamr_co_frame_t *)frame_in;
  FDCAN_TxHeaderTypeDef header;
  uint8_t data[8];
  uint32_t latest;
  uint32_t index = 0U;

  (void)ctx;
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
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &header, data) != HAL_OK)
  {
    return false;
  }
  latest = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan3); /* the mask of the element that the HAL used (1 << put index) */
  if (latest == 0U)
  {
    return false;
  }
  while ((latest & 1U) == 0U)
  {
    latest >>= 1U;
    index++;
  }
  *element = index;
  return true;
}

static uint32_t tx_hw_pending(void *ctx)
{
  (void)ctx;
  return hfdcan3.Instance->TXBRP;
}

static uint32_t tx_hw_occurred(void *ctx)
{
  (void)ctx;
  return hfdcan3.Instance->TXBTO;
}

static uint32_t tx_hw_cancelled(void *ctx)
{
  (void)ctx;
  return hfdcan3.Instance->TXBCF;
}

static void tx_hw_cancel(void *ctx, uint32_t mask)
{
  (void)ctx;
  (void)HAL_FDCAN_AbortTxRequest(&hfdcan3, mask);
}

bool board_can3_send_class(void *ctx, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint64_t now_us, uint32_t *token)
{
  uint32_t full_before;

  (void)ctx;
  if (can3_stats.started == 0U || !can3_tx_ready || can3_stats.bus_off != 0U || frame == NULL || frame->extended || frame->dlc > 8U)
  {
    can3_stats.tx_error++;
    return false;
  }
  full_before = can3_tx.refused_reserved + can3_tx.refused_full;
  if (!oamr_lift_tx_send_cb(&can3_tx, frame, cls, now_us, token))
  {
    if ((can3_tx.refused_reserved + can3_tx.refused_full) != full_before)
    {
      can3_stats.tx_full++; /* no element free, or only the one kept for a deny */
    }
    else
    {
      can3_stats.tx_error++;
    }
    return false;
  }
  can3_stats.tx_ok++; /* ACCEPTED by the controller: delivery is oamr_lift_tx_status() */
  return true;
}

oamr_lift_tx_status_t board_can3_tx_status(void *ctx, uint32_t token, uint64_t now_us)
{
  (void)ctx;
  return oamr_lift_tx_status_cb(&can3_tx, token, now_us);
}

const oamr_can_tx_t *board_can3_tx(void)
{
  return &can3_tx;
}

void board_can3_poll_state(void)
{
  FDCAN_ProtocolStatusTypeDef status;
  FDCAN_ErrorCountersTypeDef counters;

  if (can3_stats.started == 0U)
  {
    return;
  }
  {
    uint64_t now_us = 0U;

    (void)board_clock_now_us(&now_us);
    oamr_can_tx_poll(&can3_tx, now_us); /* settle what the controller has finished: the grants that were cancelled, the frames that went out */
  }
  if (HAL_FDCAN_GetProtocolStatus(&hfdcan3, &status) == HAL_OK)
  {
    can3_stats.bus_off = (status.BusOff != 0U) ? 1U : 0U;
    can3_stats.error_passive = (status.ErrorPassive != 0U) ? 1U : 0U;
  }
  if (HAL_FDCAN_GetErrorCounters(&hfdcan3, &counters) == HAL_OK)
  {
    can3_stats.tx_error_counter = counters.TxErrorCnt;
    can3_stats.rx_error_counter = counters.RxErrorCnt;
  }
}

/* SPDX-License-Identifier: MIT */
#include "board_can.h"
#include "board_fdcan_rx.h"
#include "oamr/can_tx_tracker.h"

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
volatile uint32_t board_can_tx_record[BOARD_CAN_TX_REC_WORDS];

/* ---- the transmit side: the tracker of firmware/transport on the registers of FDCAN1 ---------------------------------------------------------------------- */

static oamr_can_tx_t can1_tx;
static uint64_t last_stop_request_us;
static uint32_t last_stop_seq; /* the identity of the last stop-class request (CONTROL or STOP_ZERO) */
static bool stop_zero_marked;  /* the zero velocity frame that is being sent is the supervisor's, part of a stop */

static uint32_t tx_hw_free(void *ctx)
{
  (void)ctx;
  return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1);
}

static bool tx_hw_add(void *ctx, const void *frame_in, uint32_t *element_index)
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
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data) != HAL_OK)
  {
    return false;
  }
  latest = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1); /* the mask of the element that the HAL used (1 << put index) */
  if (latest == 0U)
  {
    return false;
  }
  while ((latest & 1U) == 0U)
  {
    latest >>= 1U;
    index++;
  }
  *element_index = index;
  return true;
}

static uint32_t tx_hw_pending(void *ctx)
{
  (void)ctx;
  return hfdcan1.Instance->TXBRP;
}

static uint32_t tx_hw_occurred(void *ctx)
{
  (void)ctx;
  return hfdcan1.Instance->TXBTO;
}

static uint32_t tx_hw_cancelled(void *ctx)
{
  (void)ctx;
  return hfdcan1.Instance->TXBCF;
}

static void tx_hw_cancel(void *ctx, uint32_t mask)
{
  (void)ctx;
  (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, mask);
}

static void tx_sync_record(void)
{
  volatile uint32_t *r = board_can_tx_record;
  uint64_t bus_us = 0U;

  r[BOARD_CAN_TX_REC_SENT_TARGET] = can1_tx.sent[OAMR_CAN_TX_CLASS_TARGET];
  r[BOARD_CAN_TX_REC_SENT_ZERO] = can1_tx.sent[OAMR_CAN_TX_CLASS_ZERO];
  r[BOARD_CAN_TX_REC_SENT_CONTROL] = can1_tx.sent[OAMR_CAN_TX_CLASS_CONTROL];
  r[BOARD_CAN_TX_REC_SENT_OTHER] = can1_tx.sent[OAMR_CAN_TX_CLASS_OTHER];
  r[BOARD_CAN_TX_REC_SENT_STOP_ZERO] = can1_tx.sent[OAMR_CAN_TX_CLASS_STOP_ZERO];
  r[BOARD_CAN_TX_REC_COALESCED] = can1_tx.coalesced;
  r[BOARD_CAN_TX_REC_RETIRED_BEFORE_REUSE] = can1_tx.retired_before_reuse;
  r[BOARD_CAN_TX_REC_REFUSED_RESERVED] = can1_tx.refused_reserved;
  r[BOARD_CAN_TX_REC_REFUSED_FULL] = can1_tx.refused_full;
  r[BOARD_CAN_TX_REC_ERRORS] = can1_tx.errors;
  r[BOARD_CAN_TX_REC_CANCEL_REQUESTS] = can1_tx.cancel_requests;
  r[BOARD_CAN_TX_REC_TARGETS_CANCELLED] = can1_tx.targets_cancelled;
  r[BOARD_CAN_TX_REC_CANCEL_LOST_RACE] = can1_tx.cancel_lost_race;
  r[BOARD_CAN_TX_REC_TRANSMITTED] = can1_tx.transmitted;
  r[BOARD_CAN_TX_REC_UNKNOWN_COMPLETIONS] = can1_tx.unknown_completions;
  r[BOARD_CAN_TX_REC_RESERVE_TARGET] = can1_tx.reserve_target;
  r[BOARD_CAN_TX_REC_RESERVE_OTHER] = can1_tx.reserve_other;
  (void)oamr_can_tx_outcome(&can1_tx, last_stop_seq, &bus_us); /* the transmission of THAT request, not of a later frame of the same class */
  r[BOARD_CAN_TX_REC_LAST_STOP_REQUEST_US_LO] = (uint32_t)(last_stop_request_us & 0xFFFFFFFFU);
  r[BOARD_CAN_TX_REC_LAST_STOP_REQUEST_US_HI] = (uint32_t)(last_stop_request_us >> 32);
  r[BOARD_CAN_TX_REC_LAST_STOP_BUS_US_LO] = (uint32_t)(bus_us & 0xFFFFFFFFU);
  r[BOARD_CAN_TX_REC_LAST_STOP_BUS_US_HI] = (uint32_t)(bus_us >> 32);
}

void board_can1_cancel_obsolete_targets(void)
{
  uint64_t now_us = 0U;

  if (can1_stats.started == 0U)
  {
    return;
  }
  (void)board_clock_now_us(&now_us);
  (void)oamr_can_tx_cancel_targets(&can1_tx, now_us);
  tx_sync_record();
}

void board_can1_mark_stop_zero(bool marked)
{
  stop_zero_marked = marked;
}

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
  {
    const oamr_can_tx_hw_t tx_hw = {tx_hw_free, tx_hw_add, tx_hw_pending, tx_hw_occurred, tx_hw_cancelled, tx_hw_cancel};

    if (!oamr_can_tx_init(&can1_tx, &tx_hw, NULL, OAMR_CAN1_TX_RESERVE_TARGET, OAMR_CAN1_TX_RESERVE_OTHER))
    {
      return false;
    }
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
  return can1_stats.started != 0U && can1_stats.bus_off == 0U && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > OAMR_CAN1_TX_RESERVE_OTHER; /* for the frames that wait for room: the last elements are the stop's */
}

bool board_can1_send(void *ctx, const oamr_co_frame_t *frame)
{
  (void)ctx;
  return board_can1_send_ex(frame, NULL);
}

board_can1_tx_t board_can1_tx_outcome(uint32_t seq, uint64_t *bus_us)
{
  uint64_t now_us = 0U;
  uint64_t t = 0U;
  oamr_can_tx_outcome_t outcome;

  if (can1_stats.started == 0U)
  {
    return BOARD_CAN1_TX_LOST;
  }
  (void)board_clock_now_us(&now_us);
  oamr_can_tx_poll(&can1_tx, now_us);
  outcome = oamr_can_tx_outcome(&can1_tx, seq, &t);
  if (outcome == OAMR_CAN_TX_OUTCOME_TRANSMITTED)
  {
    if (bus_us != NULL)
    {
      *bus_us = t;
    }
    return BOARD_CAN1_TX_DONE;
  }
  return (outcome == OAMR_CAN_TX_OUTCOME_PENDING) ? BOARD_CAN1_TX_PENDING : BOARD_CAN1_TX_LOST;
}

bool board_can1_send_ex(const oamr_co_frame_t *frame, uint32_t *seq)
{
  uint64_t now_us = 0U;
  oamr_can_tx_class_t cls;
  oamr_can_tx_result_t result;

  if (seq != NULL)
  {
    *seq = 0U;
  }
  if (can1_stats.started == 0U || frame == NULL || frame->extended || frame->dlc > 8U)
  {
    can1_stats.tx_error++;
    return false;
  }
  (void)board_clock_now_us(&now_us);
  cls = oamr_can_tx_classify_canopen(frame->id, frame->dlc, frame->data, OAMR_ZLAC_NODE_ID);
  if (cls == OAMR_CAN_TX_CLASS_ZERO && stop_zero_marked)
  {
    cls = OAMR_CAN_TX_CLASS_STOP_ZERO; /* the zero of a stop has the last element; the cyclic zero of a disabled drive is coalesced and has not */
  }
  result = oamr_can_tx_send_ex(&can1_tx, frame, frame->id, cls, now_us, seq); /* a stop-class frame first cancels the targets that are still queued */
  if (result == OAMR_CAN_TX_SENT || result == OAMR_CAN_TX_COALESCED)
  {
    if ((cls == OAMR_CAN_TX_CLASS_CONTROL || cls == OAMR_CAN_TX_CLASS_STOP_ZERO) && seq != NULL)
    {
      last_stop_request_us = now_us;
      last_stop_seq = *seq;
    }
    else if (cls == OAMR_CAN_TX_CLASS_CONTROL || cls == OAMR_CAN_TX_CLASS_STOP_ZERO)
    {
      last_stop_request_us = now_us;
    }
    can1_stats.tx_ok++; /* a coalesced zero is accepted: a zero frame that is waiting serves it (counted apart in board_can_tx_record) */
    tx_sync_record();
    return true;
  }
  if (result == OAMR_CAN_TX_ERROR)
  {
    can1_stats.tx_error++;
  }
  else
  {
    can1_stats.tx_full++; /* full, or only the room kept for the stop traffic is left (counted apart in board_can_tx_record) */
  }
  tx_sync_record();
  return false;
}

void board_can1_poll_state(void)
{
  FDCAN_ProtocolStatusTypeDef status;
  FDCAN_ErrorCountersTypeDef counters;

  if (can1_stats.started == 0U)
  {
    return;
  }
  {
    uint64_t now_us = 0U;

    (void)board_clock_now_us(&now_us);
    oamr_can_tx_poll(&can1_tx, now_us); /* what the controller has transmitted or cancelled since the last pass */
    tx_sync_record();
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

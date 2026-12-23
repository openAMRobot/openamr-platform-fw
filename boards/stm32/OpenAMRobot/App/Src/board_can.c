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
static uint64_t last_accept_us; /* the acceptance time (the clock read right after the controller took it) of the frame that served the last accepted request */
static uint64_t tx_hw_fence(void *ctx);
static uint64_t tx_hw_clock(void *ctx);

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
  r[BOARD_CAN_TX_REC_SENT_COMMAND] = can1_tx.sent[OAMR_CAN_TX_CLASS_COMMAND];
  r[BOARD_CAN_TX_REC_COMMANDS_CANCELLED] = can1_tx.commands_cancelled;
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

uint64_t board_can1_last_accept_us(void)
{
  return last_accept_us;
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
  /* The shared pop helper (board_fdcan_rx.c) is qualified in blocking mode, where the get index is the controller's own. The overwrite mode is not enabled anywhere and must not be: the
   * copied HAL branch for it wraps with the FIFO size as a mask, not modulo it (independent firmware audit, 19 Dec spot-check, finding H6). Checked before the notification and the start;
   * a controller that is not in blocking mode does not start (the drive path reports it as its start fault). */
  if (((hfdcan1.Instance->RXF0C & FDCAN_RXF0C_F0OM) >> FDCAN_RXF0C_F0OM_Pos) != FDCAN_RX_FIFO_BLOCKING)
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
    oamr_can_tx_set_time_source(&can1_tx, tx_hw_clock, tx_hw_fence);
  }
  last_stop_request_us = 0U;
  last_stop_seq = 0U;
  can1_stats.started = 1U;
  return true;
}

/* Take every frame that the controller holds out of its receive FIFO and into the software queue, stamping each with now_us. Called by the receive interrupt and by the fence of the transmit
 * tracker; both with the interrupts masked or in the interrupt itself, so there is one caller at a time. */
static void can1_rx_drain(uint64_t now_us)
{
  oamr_fdcan_rx_frame_t element;

  for (;;)
  {
    uint32_t next;
    const board_fdcan_rx_result_t result = board_fdcan_rx_fifo0_pop(&hfdcan1, &element);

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

/* The fence of the transmit tracker (independent firmware audit, 19 Dec round-4 spot-check, finding H2). The tracker calls it after it has read the completion flags. With the interrupts masked
 * (so that the receive interrupt cannot run between the two steps) the receive FIFO is drained, every frame in it stamped with the clock read here, and that clock value is returned: it is
 * not earlier than the transmission, and every frame that the controller had received before this call is stamped at or before it. A frame that arrives after is stamped by its interrupt
 * with a clock that is not earlier. A status frame whose stamp is after the transmission time was therefore received after the controller reported the transmission. */
static uint64_t tx_hw_fence(void *ctx)
{
  const uint32_t primask = __get_PRIMASK();
  uint64_t now_us = 0U;

  (void)ctx;
  __disable_irq();
  (void)board_clock_now_us(&now_us);
  can1_rx_drain(now_us);
  __set_PRIMASK(primask);
  return now_us;
}

static uint64_t tx_hw_clock(void *ctx)
{
  uint64_t now_us = 0U;

  (void)ctx;
  (void)board_clock_now_us(&now_us);
  return now_us;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  uint64_t now_us = 0U;

  if (hfdcan == &hfdcan3)
  {
    board_can3_rx_fifo0(hfdcan, RxFifo0ITs); /* the lift bus (lane H, Phase 3): its own queue, its own tracker; nothing of the CAN1 drain or fence */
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
  can1_rx_drain(now_us);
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
  outcome = oamr_can_tx_ordered_outcome(&can1_tx, seq, &t); /* a transmission whose order against the receive stamps is not established is not reported as done */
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
  uint32_t local_seq = 0U;
  uint32_t *identity = (seq != NULL) ? seq : &local_seq; /* a stop frame has an identity of its own even when the caller asks for none (audit finding "H2 TX diagnostics") */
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
  result = oamr_can_tx_send_ex(&can1_tx, frame, frame->id, cls, now_us, identity); /* a stop-class frame first cancels the targets that are still queued */
  if (result == OAMR_CAN_TX_SENT || result == OAMR_CAN_TX_COALESCED)
  {
    uint64_t accept_us = oamr_can_tx_accept_time(&can1_tx, *identity); /* the frame that serves this request: for a coalesced zero, the one that is waiting */

    if (accept_us == 0U)
    {
      accept_us = now_us;
    }
    last_accept_us = accept_us;
    if (cls == OAMR_CAN_TX_CLASS_CONTROL || cls == OAMR_CAN_TX_CLASS_STOP_ZERO)
    {
      last_stop_request_us = accept_us; /* the record pairs this acceptance with the transmission of THIS frame (last_stop_seq), the controlword's or the stop-zero's */
      last_stop_seq = *identity;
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

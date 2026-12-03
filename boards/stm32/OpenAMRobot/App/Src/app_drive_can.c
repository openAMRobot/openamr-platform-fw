/* SPDX-License-Identifier: MIT */
#include "app_drive_can.h"

#include "fdcan_adapter.h"
#include "main.h"

#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

#ifndef OAMR_DRIVE_CAN_NO_OUTPUT
#define OAMR_DRIVE_CAN_NO_OUTPUT 0
#endif

static oamr_can_tx_queue_t tx_queue;
static oamr_can_tx_record_t tx_record;
static uint32_t tx_blocked; /* output adapter refused: not normal mode, bus-off, recovery */
static uint32_t tx_errors;  /* HAL refused, or frame invalid */

void app_drive_can_init(void)
{
  (void)oamr_can_tx_queue_init(&tx_queue);
  oamr_can_tx_record_reset(&tx_record);
  tx_blocked = 0U;
  tx_errors = 0U;
}

bool app_drive_can_no_output(void)
{
  return OAMR_DRIVE_CAN_NO_OUTPUT != 0;
}

bool app_drive_can_tx_possible(void)
{
  return !app_drive_can_no_output() && (hfdcan1.Instance == FDCAN1) &&
         (hfdcan1.Init.Mode == FDCAN_MODE_NORMAL) && (hfdcan1.Init.TxFifoQueueElmtsNbr > 0U);
}

bool app_drive_can_send(void *ctx, const oamr_co_frame_t *frame)
{
  oamr_can_frame_t raw;

  (void)ctx;
  if ((frame == NULL) || frame->extended || (frame->id > 0x7FFU) || (frame->dlc > 8U))
  {
    tx_errors++;
    return false;
  }
  memset(&raw, 0, sizeof(raw));
  raw.id = frame->id;
  raw.id_type = OAMR_CAN_ID_STANDARD;
  raw.dlc = frame->dlc;
  memcpy(raw.data, frame->data, frame->dlc);
  return oamr_can_tx_queue_push(&tx_queue, &raw) == OAMR_STATUS_OK;
}

static bool submit_fdcan1(void *ctx, const oamr_can_frame_t *frame)
{
  oamr_status_t st = fdcan_adapter_send_drive_frame(frame);

  (void)ctx;
  if (st == OAMR_STATUS_INVALID)
  {
    tx_blocked++;
  }
  else if (st != OAMR_STATUS_OK)
  {
    tx_errors++;
  }
  return st == OAMR_STATUS_OK;
}

void app_drive_can_flush(void)
{
  if (app_drive_can_no_output())
  {
    (void)oamr_can_tx_queue_drain(&tx_queue, OAMR_CAN_TX_QUEUE_CAPACITY,
                                  oamr_can_tx_record_submit, &tx_record);
    return;
  }
  if (app_drive_can_bus_off())
  {
    (void)oamr_can_tx_queue_flush(&tx_queue);
    return;
  }
  (void)oamr_can_tx_queue_drain(&tx_queue, fdcan_adapter_drive_tx_free(), submit_fdcan1, NULL);
}

const oamr_can_tx_counters_t *app_drive_can_tx_counters(void)
{
  return &tx_queue.counters;
}

const oamr_can_tx_record_t *app_drive_can_record(void)
{
  return &tx_record;
}

bool app_drive_can_receive(oamr_co_frame_t *frame)
{
  oamr_can_frame_t raw;

  if (frame == NULL)
  {
    return false;
  }
  for (;;)
  {
    if (fdcan_adapter_receive(FDCAN_ADAPTER_FDCAN1, &raw) != OAMR_STATUS_OK)
    {
      return false;
    }
    if ((raw.id_type != OAMR_CAN_ID_STANDARD) || (raw.dlc > 8U))
    {
      continue; /* the adapter filters extended IDs already */
    }
    memset(frame, 0, sizeof(*frame));
    frame->id = raw.id;
    frame->dlc = raw.dlc;
    frame->extended = false;
    memcpy(frame->data, raw.data, raw.dlc);
    return true;
  }
}

bool app_drive_can_bus_off(void)
{
  fdcan_adapter_diagnostics_t d;

  if (!fdcan_adapter_diagnostics(FDCAN_ADAPTER_FDCAN1, &d))
  {
    return false;
  }
  return d.bus_off;
}

uint32_t app_drive_can_tx_blocked(void)
{
  return tx_blocked;
}

uint32_t app_drive_can_tx_errors(void)
{
  return tx_errors;
}

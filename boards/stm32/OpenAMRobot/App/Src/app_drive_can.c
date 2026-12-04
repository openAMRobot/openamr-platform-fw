/* SPDX-License-Identifier: MIT */
#include "app_drive_can.h"

#include "fdcan_adapter.h"
#include "main.h"

#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

#ifndef OAMR_DRIVE_CAN_NO_OUTPUT
#define OAMR_DRIVE_CAN_NO_OUTPUT 0
#endif

static oamr_can_tx_record_t tx_record;
static oamr_can_frame_t target;
static bool target_pending;
static bool target_nonzero;
static uint64_t target_stamp_us;
static uint64_t active_stamp_us;
static uint32_t active_target;
static uint32_t commissioning_buffers;
static bool cancel_commissioning;
static uint32_t tx_blocked;
static uint32_t tx_errors;
static uint64_t target_blocked_since_us;

void app_drive_can_init(void)
{
  oamr_can_tx_record_reset(&tx_record);
  memset(&target, 0, sizeof(target));
  target_pending = false;
  active_target = 0U;
  commissioning_buffers = 0U;
  cancel_commissioning = false;
  tx_blocked = 0U;
  tx_errors = 0U;
  target_blocked_since_us = 0U;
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

static uint32_t pending_buffers(void)
{
  return hfdcan1.Instance == FDCAN1 ? hfdcan1.Instance->TXBRP : 0U;
}

static oamr_status_t submit(const oamr_can_frame_t *frame)
{
  oamr_status_t st;

  if (app_drive_can_no_output())
  {
    (void)oamr_can_tx_record_submit(&tx_record, frame);
    return OAMR_STATUS_OK;
  }
  /* Reap ownership before any completed slot can be reused by this producer. */
  uint32_t pending = pending_buffers();
  active_target &= pending;
  commissioning_buffers &= pending;
  st = fdcan_adapter_send_drive_frame(frame);
  if (st == OAMR_STATUS_INVALID || st == OAMR_STATUS_OVERFLOW)
  {
    tx_blocked++;
  }
  else if (st != OAMR_STATUS_OK)
  {
    tx_errors++;
  }
  return st;
}

bool app_drive_can_ordered_ready(void *ctx)
{
  (void)ctx;
  if ((target_pending && !target_nonzero) || cancel_commissioning)
  {
    return false;
  }
  return app_drive_can_no_output() || fdcan_adapter_drive_tx_free() > 0U;
}

bool app_drive_can_send(void *ctx, const oamr_co_frame_t *frame)
{
  oamr_can_frame_t raw = {0};

  if ((frame == NULL) || frame->extended || (frame->id > 0x7FFU) || (frame->dlc > 8U))
  {
    tx_errors++;
    return false;
  }
  raw.id = frame->id;
  raw.id_type = OAMR_CAN_ID_STANDARD;
  raw.dlc = frame->dlc;
  memcpy(raw.data, frame->data, frame->dlc);
  if (raw.id > 0x300U && raw.id <= 0x37FU && raw.dlc == 8U)
  {
    static const uint8_t zero[8] = {0};
    bool nonzero = memcmp(raw.data, zero, sizeof(zero)) != 0;

    /* Finish submitting a requested stop before accepting a new nonzero target. */
    if (nonzero && target_pending && !target_nonzero)
    {
      return false;
    }
    target = raw;
    target_nonzero = nonzero;
    target_pending = true;
    target_stamp_us = *(const uint64_t *)ctx;
    return true;
  }
  if ((target_pending && !target_nonzero) || cancel_commissioning ||
      submit(&raw) != OAMR_STATUS_OK)
  {
    return false;
  }
  if (!app_drive_can_no_output())
  {
    commissioning_buffers |= HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
  }
  return true;
}

bool app_drive_can_has_nonzero(void)
{
  return (target_pending && target_nonzero) || (active_target & pending_buffers()) != 0U;
}

void app_drive_can_stop(void)
{
  if (target.id != 0U)
  {
    memset(target.data, 0, sizeof(target.data));
    target_nonzero = false;
    target_pending = true;
  }
}

void app_drive_can_new_session(void)
{
  cancel_commissioning = true;
  app_drive_can_stop();
}

void app_drive_can_flush(uint64_t now_us, bool allowed)
{
  const uint64_t target_lifetime_us = 20000U; /* one 50 Hz control period */
  uint32_t pending = pending_buffers();
  bool bus_off = app_drive_can_bus_off();
  bool stop = !allowed || bus_off || cancel_commissioning || app_drive_can_tx_failed(now_us);
  uint32_t cancel;

  active_target &= pending;
  commissioning_buffers &= pending;
  cancel = cancel_commissioning ? commissioning_buffers : 0U;
  if (commissioning_buffers == 0U)
  {
    cancel_commissioning = false;
  }

  if (active_target != 0U &&
      (stop || now_us - active_stamp_us >= target_lifetime_us ||
       (target_pending && !target_nonzero)))
  {
    cancel |= active_target;
    stop = true;
  }
  if (cancel != 0U)
  {
    /* Only request cancellation of owned slots. A frame already on the wire
     * may win the race. Keep ownership until TXBRP clears. */
    (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, cancel);
  }
  if (target_pending && target_nonzero &&
      (stop || now_us - target_stamp_us >= target_lifetime_us))
  {
    memset(target.data, 0, sizeof(target.data));
    target_nonzero = false;
  }
  if (!target_pending && stop && active_target != 0U)
  {
    memset(target.data, 0, sizeof(target.data));
    target_nonzero = false;
    target_pending = true;
  }
  if (bus_off || !target_pending || (target_nonzero && active_target != 0U))
  {
    return;
  }
  oamr_status_t status = submit(&target);
  if (status == OAMR_STATUS_OK)
  {
    target_pending = false;
    target_blocked_since_us = 0U;
    if (target_nonzero && !app_drive_can_no_output())
    {
      active_target = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
      active_stamp_us = target_stamp_us;
    }
  }
  else
  {
    if (target_blocked_since_us == 0U)
    {
      target_blocked_since_us = now_us;
    }
    if (status != OAMR_STATUS_INVALID && status != OAMR_STATUS_OVERFLOW && target_nonzero)
    {
      app_drive_can_stop();
    }
  }
}

const oamr_can_tx_record_t *app_drive_can_record(void)
{
  return &tx_record;
}

bool app_drive_can_receive(oamr_co_frame_t *frame, uint32_t *capture_ms)
{
  oamr_can_frame_t raw;

  if (frame == NULL || capture_ms == NULL)
  {
    return false;
  }
  if (fdcan_adapter_receive(FDCAN_ADAPTER_FDCAN1, &raw) != OAMR_STATUS_OK ||
      raw.id_type != OAMR_CAN_ID_STANDARD || raw.dlc > 8U)
  {
    return false;
  }
  memset(frame, 0, sizeof(*frame));
  frame->id = raw.id;
  frame->dlc = raw.dlc;
  memcpy(frame->data, raw.data, raw.dlc);
  *capture_ms = (uint32_t)(raw.timestamp_us / UINT64_C(1000));
  return true;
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

bool app_drive_can_tx_failed(uint64_t now_us)
{
  /* Three wheel-loop periods of blocked admission. A zero target remains
   * eligible for submission so recovered capacity can be observed. */
  return target_blocked_since_us != 0U && now_us - target_blocked_since_us >= 60000U;
}

uint32_t app_drive_can_tx_blocked(void)
{
  return tx_blocked;
}

uint32_t app_drive_can_tx_errors(void)
{
  return tx_errors;
}

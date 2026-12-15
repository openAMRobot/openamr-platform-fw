/* SPDX-License-Identifier: MIT */
#include "app_drive_can.h"

#include "fdcan_adapter.h"
#include "main.h"

#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

static uint32_t tx_blocked;
static uint32_t tx_errors;

bool app_drive_can_tx_possible(void)
{
  return (hfdcan1.Instance == FDCAN1) && (hfdcan1.Init.Mode == FDCAN_MODE_NORMAL) &&
         (hfdcan1.Init.TxFifoQueueElmtsNbr > 0U);
}

static uint32_t dlc_code(uint8_t dlc)
{
  static const uint32_t codes[9] = {FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
                                    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
                                    FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8};
  return codes[dlc];
}

bool app_drive_can_send(void *ctx, const oamr_co_frame_t *frame)
{
  FDCAN_TxHeaderTypeDef header;

  (void)ctx;
  if ((frame == NULL) || frame->extended || (frame->id > 0x7FFU) || (frame->dlc > 8U))
  {
    tx_errors++;
    return false;
  }
  if (!app_drive_can_tx_possible())
  {
    tx_blocked++;
    return false;
  }
  memset(&header, 0, sizeof(header));
  header.Identifier = frame->id;
  header.IdType = FDCAN_STANDARD_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = dlc_code(frame->dlc);
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = FDCAN_BRS_OFF;
  header.FDFormat = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, frame->data) != HAL_OK)
  {
    tx_errors++;
    return false;
  }
  return true;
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

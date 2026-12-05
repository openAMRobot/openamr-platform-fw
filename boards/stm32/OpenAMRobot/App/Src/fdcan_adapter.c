#include "main.h"
#include "fdcan_adapter.h"
#include "app_time.h"

#include "oamr/fdcan_recovery.h"

#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

#define FDCAN_ADAPTER_RX_MASK                                                            \
  (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL |                              \
   FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
#define FDCAN_ADAPTER_ERROR_MASK                                                         \
  (FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_BUS_OFF |                 \
   FDCAN_IT_ERROR_LOGGING_OVERFLOW | FDCAN_IT_RAM_ACCESS_FAILURE |                      \
   FDCAN_IT_RAM_WATCHDOG | FDCAN_IT_ARB_PROTOCOL_ERROR |                                \
   FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_RESERVED_ADDRESS_ACCESS)
#define FDCAN_ADAPTER_NOTIFICATION_MASK (FDCAN_ADAPTER_RX_MASK | FDCAN_ADAPTER_ERROR_MASK)
#define FDCAN_ADAPTER_TX_MASK (FDCAN_IT_TX_COMPLETE | FDCAN_IT_TX_ABORT_COMPLETE)

typedef struct
{
  FDCAN_HandleTypeDef *handle;
  FDCAN_GlobalTypeDef *instance;
  oamr_bounded_queue_t queue;
  oamr_can_frame_t queue_storage[FDCAN_ADAPTER_RX_QUEUE_CAPACITY];
  volatile fdcan_adapter_diagnostics_t diagnostics;
  oamr_fdcan_recovery_t recovery;
  oamr_fdcan_recovery_event_t recovery_events[4];
  bool recovery_initialized;
} fdcan_adapter_state_t;

static fdcan_adapter_state_t buses[FDCAN_ADAPTER_BUS_COUNT] =
{
  { .handle = &hfdcan1, .instance = FDCAN1 },
  { .handle = &hfdcan2, .instance = FDCAN2 },
  { .handle = &hfdcan3, .instance = FDCAN3 }
};

static void fdcan_adapter_increment(volatile uint32_t *counter)
{
  if (*counter < UINT32_MAX)
  {
    ++(*counter);
  }
}

static fdcan_adapter_state_t *fdcan_adapter_from_handle(const FDCAN_HandleTypeDef *hfdcan)
{
  size_t i;

  if (hfdcan == NULL)
  {
    return NULL;
  }
  for (i = 0U; i < (size_t)FDCAN_ADAPTER_BUS_COUNT; ++i)
  {
    if (hfdcan == buses[i].handle)
    {
      return &buses[i];
    }
  }
  return NULL;
}

static uint32_t fdcan_adapter_dlc_to_bytes(uint32_t dlc)
{
  static const uint8_t lengths[16] =
  {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U,
    8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
  };

  return dlc <= FDCAN_DLC_BYTES_64 ? lengths[dlc] : UINT32_MAX;
}

static uint32_t fdcan_adapter_tx_mask(const fdcan_adapter_state_t *state)
{
  uint32_t count = state->handle->Init.TxBuffersNbr + state->handle->Init.TxFifoQueueElmtsNbr;
  return count >= 32U ? UINT32_MAX : (UINT32_C(1) << count) - 1U;
}

static bool fdcan_adapter_start_bus(fdcan_adapter_state_t *state)
{
  if (!state->recovery_initialized)
  {
    state->recovery_initialized =
        oamr_fdcan_recovery_init(&state->recovery, state->recovery_events,
                                 sizeof(state->recovery_events), 4U) == OAMR_STATUS_OK;
    if (!state->recovery_initialized)
    {
      return false;
    }
  }
  FDCAN_FilterTypeDef filter = {0};
  bool is_daly = state->instance == FDCAN2;
  bool is_drive = state->instance == FDCAN1;
  uint32_t tx_mask = fdcan_adapter_tx_mask(state);
  bool has_tx = state->handle->Init.Mode == FDCAN_MODE_NORMAL && tx_mask != 0U;
  HAL_StatusTypeDef status;

  filter.FilterIndex = 0U;
  filter.FilterType = (is_daly || is_drive) ? FDCAN_FILTER_MASK : FDCAN_FILTER_RANGE;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  if (is_daly)
  {
    filter.FilterID1 = FDCAN_ADAPTER_DALY_RX_ID;
    filter.FilterID2 = OAMR_CAN_EXTENDED_ID_MAX;
  }
  else if (is_drive)
  {
    filter.FilterID1 = FDCAN_ADAPTER_DRIVE_FILTER_ID;
    filter.FilterID2 = FDCAN_ADAPTER_DRIVE_FILTER_MASK;
  }
  else
  {
    filter.FilterID1 = 0U;
    filter.FilterID2 = OAMR_CAN_STANDARD_ID_MAX;
  }
  if (is_daly)
  {
    filter.IdType = FDCAN_EXTENDED_ID;
    status = HAL_FDCAN_ConfigFilter(state->handle, &filter);
  }
  else
  {
    filter.IdType = FDCAN_STANDARD_ID;
    status = HAL_FDCAN_ConfigFilter(state->handle, &filter);
  }
  if (status != HAL_OK)
  {
    return false;
  }

  /* FDCAN2 rejects every unmatched standard/extended ID. FDCAN1 accepts the
   * CANopen COB-IDs of drive node 1 only (proposal for #65, firmware owner to
   * approve). FDCAN3 keeps its broad standard receive range. All reject
   * every extended ID they do not match and every remote frame. */
  status = HAL_FDCAN_ConfigGlobalFilter(state->handle, FDCAN_REJECT,
                                        FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                        FDCAN_REJECT_REMOTE);
  if (status != HAL_OK)
  {
    return false;
  }
  status = HAL_FDCAN_ConfigInterruptLines(state->handle,
                                          FDCAN_ADAPTER_NOTIFICATION_MASK |
                                            (has_tx ? FDCAN_ADAPTER_TX_MASK : 0U),
                                          FDCAN_INTERRUPT_LINE0);
  if (status != HAL_OK)
  {
    return false;
  }
  /* RX timestamp counter, configured while the peripheral is READY (before
   * start and again after every recovery stop). */
  if ((HAL_FDCAN_ConfigTimestampCounter(state->handle, FDCAN_TIMESTAMP_PRESC_16) != HAL_OK) ||
      (HAL_FDCAN_EnableTimestampCounter(state->handle, FDCAN_TIMESTAMP_INTERNAL) != HAL_OK))
  {
    return false;
  }
  if (HAL_FDCAN_Start(state->handle) != HAL_OK)
  {
    return false;
  }
  status = HAL_FDCAN_ActivateNotification(state->handle,
                                          FDCAN_ADAPTER_NOTIFICATION_MASK, 0U);
  if ((status == HAL_OK) && has_tx)
  {
    status = HAL_FDCAN_ActivateNotification(state->handle, FDCAN_ADAPTER_TX_MASK,
                                            tx_mask);
  }
  if (status != HAL_OK)
  {
    (void)HAL_FDCAN_Stop(state->handle);
    return false;
  }
  state->diagnostics.started = true;
  return true;
}

bool fdcan_adapter_init(void)
{
  bool all_started = true;
  size_t i;

  for (i = 0U; i < (size_t)FDCAN_ADAPTER_BUS_COUNT; ++i)
  {
    fdcan_adapter_state_t *state = &buses[i];
    FDCAN_ProtocolStatusTypeDef protocol = {0};
    FDCAN_ErrorCountersTypeDef counters = {0};

    state->diagnostics = (fdcan_adapter_diagnostics_t){0};
    state->recovery_initialized = false;
    memset(&state->recovery, 0, sizeof(state->recovery));
    if ((state->handle == NULL) || (state->handle->Instance != state->instance) ||
        (oamr_bounded_queue_init(&state->queue, state->queue_storage,
                                 sizeof(state->queue_storage), sizeof(oamr_can_frame_t),
                                 FDCAN_ADAPTER_RX_QUEUE_CAPACITY) != OAMR_STATUS_OK))
    {
      fdcan_adapter_increment(&state->diagnostics.start_errors);
      all_started = false;
      continue;
    }
    if ((HAL_FDCAN_GetProtocolStatus(state->handle, &protocol) == HAL_OK) &&
        (protocol.BusOff != 0U))
    {
      state->diagnostics.bus_off = true;
    }
    if (HAL_FDCAN_GetErrorCounters(state->handle, &counters) == HAL_OK)
    {
      state->diagnostics.tx_error_count = counters.TxErrorCnt;
      state->diagnostics.rx_error_count = counters.RxErrorCnt;
    }
    if (!fdcan_adapter_start_bus(state))
    {
      fdcan_adapter_increment(&state->diagnostics.start_errors);
      state->diagnostics.last_hal_error = state->handle->ErrorCode;
      all_started = false;
    }
  }
  return all_started;
}

void fdcan_adapter_poll(uint64_t now_ms)
{
  size_t i;


  for (i = 0U; i < (size_t)FDCAN_ADAPTER_BUS_COUNT; ++i)
  {
    fdcan_adapter_state_t *state = &buses[i];
    FDCAN_ProtocolStatusTypeDef protocol = {0};
    FDCAN_ErrorCountersTypeDef counters = {0};

    if (!state->diagnostics.started)
    {
      continue;
    }
    /* The error IRQ also reads PSR and publishes protocol state. Serialize
     * those register reads and the snapshot update with that callback. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (HAL_FDCAN_GetProtocolStatus(state->handle, &protocol) == HAL_OK)
    {
      state->diagnostics.warning = protocol.Warning != 0U;
      state->diagnostics.passive = protocol.ErrorPassive != 0U;
      state->diagnostics.bus_off = protocol.BusOff != 0U;
      state->diagnostics.last_protocol_error = protocol.LastErrorCode;
    }
    else
    {
      state->diagnostics.last_hal_error = state->handle->ErrorCode;
    }
    if (HAL_FDCAN_GetErrorCounters(state->handle, &counters) == HAL_OK)
    {
      state->diagnostics.tx_error_count = counters.TxErrorCnt;
      state->diagnostics.rx_error_count = counters.RxErrorCnt;
    }
    else
    {
      state->diagnostics.last_hal_error = state->handle->ErrorCode;
    }
    __set_PRIMASK(primask);
    if (state->recovery_initialized)
    {
      oamr_fdcan_recovery_attempt_request_t request;
      uint64_t now_us = now_ms * UINT64_C(1000);

      (void)oamr_fdcan_recovery_record_error_status(
          &state->recovery, now_us, state->diagnostics.warning,
          state->diagnostics.passive, state->diagnostics.bus_off,
          (uint8_t)state->diagnostics.tx_error_count, (uint8_t)state->diagnostics.rx_error_count);
      if (oamr_fdcan_recovery_poll(&state->recovery, now_us, &request) == OAMR_STATUS_OK &&
          request.required)
      {
        oamr_status_t result = OAMR_STATUS_ERROR;
        FDCAN_ProtocolStatusTypeDef recovered_protocol = {0};

        if (HAL_FDCAN_Stop(state->handle) == HAL_OK && fdcan_adapter_start_bus(state) &&
            HAL_FDCAN_GetProtocolStatus(state->handle, &recovered_protocol) == HAL_OK &&
            recovered_protocol.BusOff == 0U)
        {
          result = OAMR_STATUS_OK;
        }

        (void)oamr_fdcan_recovery_complete_attempt(&state->recovery, now_us, result);
      }
    }
  }
}

oamr_status_t fdcan_adapter_receive(fdcan_adapter_bus_t bus,
                                    oamr_can_frame_t *frame)
{
  uint32_t primask;
  oamr_status_t status;

  if ((bus >= FDCAN_ADAPTER_BUS_COUNT) || (frame == NULL))
  {
    return OAMR_STATUS_INVALID;
  }
  /* Queue push/pop is single-producer/single-consumer; serialize the short
   * index update against the ISR without disabling other work for decoding. */
  primask = __get_PRIMASK();
  __disable_irq();
  status = oamr_bounded_queue_pop(&buses[bus].queue, frame);
  __set_PRIMASK(primask);
  return status;
}

oamr_status_t fdcan_adapter_send_daly_request(const uint8_t data[FDCAN_ADAPTER_DALY_DLC])
{
  FDCAN_TxHeaderTypeDef header = {0};
  fdcan_adapter_state_t *state = &buses[FDCAN_ADAPTER_FDCAN2];
  HAL_StatusTypeDef status;

  if ((data == NULL) || !state->diagnostics.started || !state->recovery_initialized ||
      oamr_fdcan_recovery_begin_normal_tx(&state->recovery) != OAMR_STATUS_OK)
  {
    fdcan_adapter_increment(&state->diagnostics.tx_rejected);
    return OAMR_STATUS_INVALID;
  }
  header.Identifier = FDCAN_ADAPTER_DALY_TX_ID;
  header.IdType = FDCAN_EXTENDED_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = FDCAN_DLC_BYTES_8;
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = FDCAN_BRS_OFF;
  header.FDFormat = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  status = HAL_FDCAN_AddMessageToTxFifoQ(state->handle, &header, data);
  if (status == HAL_BUSY)
  {
    return OAMR_STATUS_TIMEOUT;
  }
  if (status != HAL_OK)
  {
    fdcan_adapter_increment(&state->diagnostics.tx_hal_errors);
    state->diagnostics.last_hal_error = state->handle->ErrorCode;
    return state->handle->ErrorCode == HAL_FDCAN_ERROR_FIFO_FULL ?
             OAMR_STATUS_OVERFLOW : OAMR_STATUS_ERROR;
  }
  fdcan_adapter_increment(&state->diagnostics.tx_submitted);
  return OAMR_STATUS_OK;
}

static uint32_t fdcan_adapter_dlc_code(uint8_t dlc)
{
  static const uint32_t codes[9] =
  {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
  };

  return codes[dlc];
}

uint32_t fdcan_adapter_drive_tx_free(void)
{
  fdcan_adapter_state_t *state = &buses[FDCAN_ADAPTER_FDCAN1];

  if (!state->diagnostics.started || state->diagnostics.bus_off ||
      (state->handle->Init.Mode != FDCAN_MODE_NORMAL) ||
      (state->handle->Init.TxFifoQueueElmtsNbr == 0U))
  {
    return 0U;
  }
  return HAL_FDCAN_GetTxFifoFreeLevel(state->handle);
}

static oamr_status_t fdcan_adapter_submit_standard(fdcan_adapter_state_t *state,
                                                 const oamr_can_frame_t *frame)
{
  FDCAN_TxHeaderTypeDef header = {0};
  HAL_StatusTypeDef status;

  if ((frame == NULL) || (frame->id_type != OAMR_CAN_ID_STANDARD) ||
      !oamr_can_frame_is_valid(frame))
  {
    fdcan_adapter_increment(&state->diagnostics.tx_rejected);
    return OAMR_STATUS_INVALID;
  }
  if (!state->diagnostics.started || !state->recovery_initialized ||
      (state->handle->Init.Mode != FDCAN_MODE_NORMAL) ||
      (state->handle->Init.TxFifoQueueElmtsNbr == 0U) ||
      oamr_fdcan_recovery_begin_normal_tx(&state->recovery) != OAMR_STATUS_OK)
  {
    fdcan_adapter_increment(&state->diagnostics.tx_rejected);
    return OAMR_STATUS_INVALID;
  }
  header.Identifier = frame->id;
  header.IdType = FDCAN_STANDARD_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = fdcan_adapter_dlc_code(frame->dlc);
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = FDCAN_BRS_OFF;
  header.FDFormat = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  status = HAL_FDCAN_AddMessageToTxFifoQ(state->handle, &header, frame->data);
  if (status != HAL_OK)
  {
    fdcan_adapter_increment(&state->diagnostics.tx_hal_errors);
    state->diagnostics.last_hal_error = state->handle->ErrorCode;
    return state->handle->ErrorCode == HAL_FDCAN_ERROR_FIFO_FULL ?
             OAMR_STATUS_OVERFLOW : OAMR_STATUS_ERROR;
  }
  fdcan_adapter_increment(&state->diagnostics.tx_submitted);
  return OAMR_STATUS_OK;
}

oamr_status_t fdcan_adapter_send_drive_frame(const oamr_can_frame_t *frame)
{
  return fdcan_adapter_submit_standard(&buses[FDCAN_ADAPTER_FDCAN1], frame);
}

oamr_status_t fdcan_adapter_send_aux_frame(const oamr_can_frame_t *frame)
{
  fdcan_adapter_state_t *state = &buses[FDCAN_ADAPTER_FDCAN3];
  /* CTL-017 object dictionary at 7a0434b, section 5: RPDO2 0x310 is routed.
   * With OAMR_LIFT_NODE_NMT_START the one NMT frame "start remote node
   * 0x10" (0x000 [01 10]) is routed too: no other NMT command, no other
   * node, never RPDO1 0x210. */
  bool aux_command = frame != NULL && frame->id == 0x310U && frame->dlc == 3U &&
                     frame->data[0] <= 1U && frame->data[1] <= 100U && frame->data[2] <= 1U;
  bool lift_nmt_start = false;
#if OAMR_LIFT_NODE_NMT_START
  lift_nmt_start = frame != NULL && frame->id == 0x000U && frame->dlc == 2U &&
                   frame->data[0] == 0x01U && frame->data[1] == 0x10U;
#endif
  if (frame == NULL || frame->id_type != OAMR_CAN_ID_STANDARD ||
      (!aux_command && !lift_nmt_start))
  {
    fdcan_adapter_increment(&state->diagnostics.tx_rejected);
    return OAMR_STATUS_INVALID;
  }
  return fdcan_adapter_submit_standard(state, frame);
}

bool fdcan_adapter_diagnostics(fdcan_adapter_bus_t bus,
                               fdcan_adapter_diagnostics_t *diagnostics)
{
  uint32_t primask;

  if ((bus >= FDCAN_ADAPTER_BUS_COUNT) || (diagnostics == NULL))
  {
    return false;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  *diagnostics = buses[bus].diagnostics;
  __set_PRIMASK(primask);
  return true;
}

/* Microseconds per timestamp counter unit from the nominal bit timing:
 * bit time = prescaler x (1 + seg1 + seg2) kernel clocks. 0 when unset. */
static uint32_t fdcan_adapter_timestamp_unit_us(const FDCAN_HandleTypeDef *handle)
{
  uint64_t clocks = (uint64_t)handle->Init.NominalPrescaler *
                    (1U + handle->Init.NominalTimeSeg1 + handle->Init.NominalTimeSeg2) *
                    FDCAN_ADAPTER_TIMESTAMP_BITS_PER_UNIT;

  return (uint32_t)((clocks * UINT64_C(1000000)) / FDCAN_ADAPTER_KERNEL_CLOCK_HZ);
}

/* Capture time of a frame whose RX timestamp is rx_stamp, given the counter
 * value and monotonic time read together in this interrupt. A frame received
 * after that read (difference in the upper half of the 16-bit range) is dated
 * at the interrupt time; ages up to half the wrap period (1.05 s at
 * 500 kbit/s) are therefore exact. */
static uint64_t fdcan_adapter_capture_us(uint64_t irq_us, uint16_t irq_counter,
                                         uint32_t rx_stamp, uint32_t unit_us)
{
  uint16_t units = (uint16_t)(irq_counter - (uint16_t)rx_stamp);
  uint64_t age_us = (units < UINT16_C(0x8000)) ? ((uint64_t)units * unit_us) : 0U;

  return (age_us < irq_us) ? (irq_us - age_us) : 1U;
}

void fdcan_adapter_rx_fifo0(FDCAN_HandleTypeDef *hfdcan, uint32_t interrupts)
{
  fdcan_adapter_state_t *state = fdcan_adapter_from_handle(hfdcan);
  size_t count = 0U;
  uint64_t irq_us;
  uint16_t irq_counter;
  uint32_t unit_us;

  if ((state == NULL) || !state->diagnostics.started)
  {
    return;
  }
  fdcan_adapter_increment(&state->diagnostics.rx_events);
  if ((interrupts & (FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                     FDCAN_IT_RX_FIFO0_NEW_MESSAGE)) == 0U)
  {
    return;
  }
  if ((interrupts & (FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_RX_FIFO0_MESSAGE_LOST)) != 0U)
  {
    fdcan_adapter_increment(&state->diagnostics.rx_fifo_overflows);
  }
  /* Read the counter and the monotonic clock together, once per interrupt;
   * every frame is dated back from here by its own RX timestamp. */
  irq_counter = HAL_FDCAN_GetTimestampCounter(state->handle);
  irq_us = app_monotonic_us();
  unit_us = fdcan_adapter_timestamp_unit_us(state->handle);

  /* Drain on full/lost as well as new-message events. Bound HAL work per
   * callback to the hardware FIFO depth. */
  while ((count < FDCAN_ADAPTER_POLL_LIMIT) &&
         (HAL_FDCAN_GetRxFifoFillLevel(state->handle, FDCAN_RX_FIFO0) > 0U))
  {
    FDCAN_RxHeaderTypeDef header = {0};
    oamr_can_frame_t frame = {0};
    uint32_t length;

    if (HAL_FDCAN_GetRxMessage(state->handle, FDCAN_RX_FIFO0, &header,
                               frame.data) != HAL_OK)
    {
      fdcan_adapter_increment(&state->diagnostics.rx_hal_errors);
      state->diagnostics.last_hal_error = state->handle->ErrorCode;
      break;
    }
    length = fdcan_adapter_dlc_to_bytes(header.DataLength);
    if ((length > OAMR_CAN_MAX_DLC) || (header.FDFormat != FDCAN_CLASSIC_CAN) ||
        (header.RxFrameType != FDCAN_DATA_FRAME) ||
        ((state->instance == FDCAN2) &&
         ((header.IdType != FDCAN_EXTENDED_ID) ||
          (header.Identifier != FDCAN_ADAPTER_DALY_RX_ID) ||
          (length != FDCAN_ADAPTER_DALY_DLC))) ||
        ((state->instance != FDCAN2) && (header.IdType != FDCAN_STANDARD_ID)))
    {
      fdcan_adapter_increment(&state->diagnostics.rx_malformed_frames);
      ++count;
      continue;
    }
    frame.timestamp_us = fdcan_adapter_capture_us(irq_us, irq_counter, header.RxTimestamp,
                                                  unit_us);
    frame.id = header.Identifier;
    frame.id_type = header.IdType == FDCAN_EXTENDED_ID ?
                      OAMR_CAN_ID_EXTENDED : OAMR_CAN_ID_STANDARD;
    frame.dlc = (uint8_t)length;
    if (oamr_bounded_queue_push(&state->queue, &frame) == OAMR_STATUS_OVERFLOW)
    {
      fdcan_adapter_increment(&state->diagnostics.rx_queue_overflows);
    }
    else
    {
      fdcan_adapter_increment(&state->diagnostics.rx_frames);
    }
    ++count;
  }
}

void fdcan_adapter_tx_complete(FDCAN_HandleTypeDef *hfdcan, uint32_t buffer_indexes)
{
  fdcan_adapter_state_t *state = fdcan_adapter_from_handle(hfdcan);

  if (state != NULL && state->diagnostics.started)
  {
    for (uint32_t indexes = buffer_indexes & fdcan_adapter_tx_mask(state);
         indexes != 0U; indexes &= indexes - 1U)
    {
      fdcan_adapter_increment(&state->diagnostics.tx_complete);
    }
  }
}

void fdcan_adapter_tx_aborted(FDCAN_HandleTypeDef *hfdcan, uint32_t buffer_indexes)
{
  fdcan_adapter_state_t *state = fdcan_adapter_from_handle(hfdcan);

  if (state != NULL && state->diagnostics.started)
  {
    for (uint32_t indexes = buffer_indexes & fdcan_adapter_tx_mask(state);
         indexes != 0U; indexes &= indexes - 1U)
    {
      fdcan_adapter_increment(&state->diagnostics.tx_aborted);
    }
  }
}

void fdcan_adapter_error(FDCAN_HandleTypeDef *hfdcan)
{
  fdcan_adapter_state_t *state = fdcan_adapter_from_handle(hfdcan);

  if (state != NULL)
  {
    fdcan_adapter_increment(&state->diagnostics.error_events);
    state->diagnostics.last_hal_error = state->handle->ErrorCode;
  }
}

void fdcan_adapter_error_status(FDCAN_HandleTypeDef *hfdcan, uint32_t interrupts)
{
  fdcan_adapter_state_t *state = fdcan_adapter_from_handle(hfdcan);
  FDCAN_ProtocolStatusTypeDef protocol = {0};

  if (state == NULL)
  {
    return;
  }
  if ((interrupts & FDCAN_IT_ERROR_WARNING) != 0U)
  {
    fdcan_adapter_increment(&state->diagnostics.warning_events);
  }
  if ((interrupts & FDCAN_IT_ERROR_PASSIVE) != 0U)
  {
    fdcan_adapter_increment(&state->diagnostics.passive_events);
  }
  if ((interrupts & FDCAN_IT_BUS_OFF) != 0U)
  {
    fdcan_adapter_increment(&state->diagnostics.bus_off_events);
  }
  if (HAL_FDCAN_GetProtocolStatus(state->handle, &protocol) == HAL_OK)
  {
    state->diagnostics.warning = protocol.Warning != 0U;
    state->diagnostics.passive = protocol.ErrorPassive != 0U;
    state->diagnostics.bus_off = protocol.BusOff != 0U;
    state->diagnostics.last_protocol_error = protocol.LastErrorCode;
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t interrupts)
{
  fdcan_adapter_rx_fifo0(hfdcan, interrupts);
}

void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *hfdcan,
                                        uint32_t buffer_indexes)
{
  fdcan_adapter_tx_complete(hfdcan, buffer_indexes);
}

void HAL_FDCAN_TxBufferAbortCallback(FDCAN_HandleTypeDef *hfdcan,
                                     uint32_t buffer_indexes)
{
  fdcan_adapter_tx_aborted(hfdcan, buffer_indexes);
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
  fdcan_adapter_error(hfdcan);
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t interrupts)
{
  fdcan_adapter_error_status(hfdcan, interrupts);
}

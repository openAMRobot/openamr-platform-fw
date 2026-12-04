/* SPDX-License-Identifier: MIT */
/*
 * Base I/O glue (lane A2). See app_base_io.h.
 *
 * FDCAN3 carries the CTL-017 lift node. In the current .ioc FDCAN3 is in
 * BUS_MONITORING mode (finding H3): frames are received, nothing can be
 * sent. This module only receives on FDCAN3. Head light and Getac requests
 * (RPDO2) are encoded by firmware/lift_link but are not sent from here:
 * there is no host request path for them in PR 1 and FDCAN3 cannot
 * transmit. TODO(Evans): FDCAN3 normal mode with a Tx FIFO.
 */
#include "app_base_io.h"

#include "app_drive.h"
#include "fdcan_adapter.h"
#include "main.h"
#include "mb7060_sensor.h"
#include "oamr/reset_cause.h"
#include "sensor_dma.h"

#include <string.h>

#ifdef OAMR_BASE_UROS
#include "oamr/uros_app.h"
#endif

/* D15 proposal: heartbeat timeout 300 ms, counter gap 3, resync 3.
 * TODO(Evans): confirm against the CTL-017 commissioning record. */
#define LIFT_HEARTBEAT_TIMEOUT_MS 300U
#define LIFT_COUNTER_GAP_LIMIT 3U
#define LIFT_COUNTER_RESYNC 3U
/* Freshness limits (firmware owner decision): IMU 20 ms, range 150 ms, command 200 ms (label only). */
#define RANGE_FRESH_US 150000U
#define COMMAND_TIMEOUT_MS 200U

static oamr_lift_link_t lift;
static oamr_bs_builder_t builder;
static oamr_bs_status_t status;
static oamr_bs_aux_t aux;
static uint32_t reset_raw;
static uint32_t reset_causes;
static volatile bool initialised;
static oamr_drive_status_t drive_snapshot;

#ifdef OAMR_BASE_UROS
volatile uint32_t app_base_io_max_control_interval_ms;
static uint32_t last_control_ms;

void app_base_io_drive_service(void)
{
  if (!initialised)
  {
    return;
  }
  uint32_t now = HAL_GetTick();
  uint32_t ticks = app_drive_counters()->ticks;
  fdcan_adapter_poll(now);
  app_drive_tick();
  if (app_drive_counters()->ticks != ticks)
  {
    uint32_t interval = now - last_control_ms;
    if (ticks != 0U && interval > app_base_io_max_control_interval_ms)
    {
      app_base_io_max_control_interval_ms = interval;
    }
    last_control_ms = now;
  }
}
#endif

/* Two clocks exist on this board: HAL_GetTick (drive, TF-Luna stamps,
 * status monotonic time) and TIM13 microseconds (MB7060 stamps). Ages are
 * always computed against the clock that made the stamp. */
static uint64_t tick_base_us;
static uint32_t tick_last_ms;

static uint64_t io_now_us(void)
{
  uint32_t ms = HAL_GetTick();
  tick_base_us += (uint64_t)(uint32_t)(ms - tick_last_ms) * 1000U;
  tick_last_ms = ms;
  return tick_base_us + 1U;
}

static uint64_t tim13_age_us(uint64_t stamp_us)
{
  uint64_t t = mb7060_sensor_now_us();
  return (t >= stamp_us) ? (t - stamp_us) : 0U;
}

static uint64_t tick_age_us(uint64_t stamp_us)
{
  /* sensor_dma stamps are HAL_GetTick() * 1000 (no wrap handling there). */
  uint64_t t = (uint64_t)HAL_GetTick() * 1000U;
  return (t >= stamp_us) ? (t - stamp_us) : 0U;
}

static void range_input(oamr_bs_sensor_t *in, bool available, uint64_t age_us)
{
  if (!available)
  {
    in->state = OAMR_BS_INPUT_NO_DATA;
    in->age_us = 0U;
    return;
  }
  in->age_us = age_us;
  in->state = (in->age_us <= RANGE_FRESH_US) ? OAMR_BS_INPUT_FRESH : OAMR_BS_INPUT_STALE;
}

static void fill_inputs(oamr_bs_inputs_t *in, uint64_t now)
{
  uint8_t i;
  (void)memset(in, 0, sizeof(*in));
  in->now_us = now;
  in->drive = &drive_snapshot;
  in->lift = &lift;
  in->command_timeout_ms = COMMAND_TIMEOUT_MS;
  in->reset.causes = reset_causes;
  in->reset.raw_flags = reset_raw;
#ifdef OAMR_BASE_UROS
  in->host.host_link_known = true;
  in->host.host_link_ok = oamr_uros_app_connected();
#endif
  /* No ICM-42688-P on this board revision yet: chip select and INT1 pins
   * are not in the .ioc (finding H5). Reported ABSENT, never OK. */
  in->imu.state = OAMR_BS_INPUT_ABSENT;
  for (i = 0U; i < 4U; ++i)
  {
    mb7060_sensor_status_t st;
    if (mb7060_sensor_status(i, &st))
    {
      range_input(&in->range[i], st.available, st.available ? tim13_age_us(st.timestamp_us) : 0U);
    }
    else
    {
      in->range[i].state = OAMR_BS_INPUT_ABSENT;
    }
  }
  for (i = 0U; i < 2U; ++i)
  {
    oamr_tfl_sample_t s;
    uint64_t stamp = 0U;
    bool ok = sensor_dma_latest_tfluna((sensor_dma_channel_t)i, &s, &stamp);
    range_input(&in->cliff[i], ok && (stamp != 0U), tick_age_us(stamp));
  }
}

#ifdef OAMR_BASE_UROS
/* ---- USART3 serial transport (HDLC framing done by micro-XRCE) ---- */
#define UROS_RX_RING 2048U
static uint8_t rx_ring[UROS_RX_RING];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static uint8_t rx_byte;
static volatile uint32_t rx_overruns;
static volatile uint32_t uart_errors;
static volatile bool uart_open;
static volatile bool rx_failed;

static bool t_close(void *ctx)
{
  (void)ctx;
  HAL_NVIC_DisableIRQ(USART3_IRQn);
  uart_open = false;
  HAL_StatusTypeDef result = HAL_UART_AbortReceive(&huart3);
  __HAL_UART_SEND_REQ(&huart3, UART_RXDATA_FLUSH_REQUEST);
  __HAL_UART_CLEAR_FLAG(&huart3, UART_CLEAR_PEF | UART_CLEAR_FEF |
                        UART_CLEAR_NEF | UART_CLEAR_OREF);
  HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
  rx_head = 0U;
  rx_tail = 0U;
  rx_failed = false;
  return result == HAL_OK;
}

static bool t_open(void *ctx)
{
  if (!t_close(ctx))
  {
    return false;
  }
  if (HAL_UART_Receive_IT(&huart3, &rx_byte, 1U) != HAL_OK)
  {
    (void)t_close(ctx);
    return false;
  }
  uart_open = true;
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  return true;
}

static size_t t_write(void *ctx, const uint8_t *buf, size_t len, uint8_t *err)
{
  (void)ctx;
  /* Blocking transmit with a bound: 115200 baud is ~11.5 bytes/ms. */
  if (!uart_open || rx_failed ||
      HAL_UART_Transmit(&huart3, (uint8_t *)(uintptr_t)buf, (uint16_t)len,
                        (uint32_t)(len / 8U) + 5U) != HAL_OK)
  {
    *err = 1U;
    return 0U;
  }
  return len;
}

static size_t t_read(void *ctx, uint8_t *buf, size_t len, int timeout, uint8_t *err)
{
  uint32_t start = HAL_GetTick();
  size_t n = 0U;
  (void)ctx;
  for (;;)
  {
    if (!uart_open || rx_failed)
    {
      *err = 1U;
      return 0U;
    }
    while ((n < len) && (rx_tail != rx_head))
    {
      __DMB();
      buf[n++] = rx_ring[rx_tail];
      __DMB();
      rx_tail = (uint16_t)((rx_tail + 1U) % UROS_RX_RING);
    }
    if ((n > 0U) || (timeout <= 0) || ((HAL_GetTick() - start) >= (uint32_t)timeout))
    {
      return n;
    }
  }
}

void app_base_io_uart_rx(UART_HandleTypeDef *huart)
{
  uint16_t next;
  if ((huart == NULL) || (huart->Instance != USART3) || !uart_open)
  {
    return;
  }
  next = (uint16_t)((rx_head + 1U) % UROS_RX_RING);
  if (next != rx_tail)
  {
    rx_ring[rx_head] = rx_byte;
    __DMB();
    rx_head = next;
  }
  else
  {
    rx_overruns++;
    rx_failed = true;
    return;
  }
  if (HAL_UART_Receive_IT(&huart3, &rx_byte, 1U) != HAL_OK)
  {
    uart_errors++;
    rx_failed = true;
  }
}

void app_base_io_uart_error(UART_HandleTypeDef *huart)
{
  if ((huart == NULL) || (huart->Instance != USART3) || !uart_open)
  {
    return;
  }
  /* Some HAL errors leave RxState busy. Let session teardown abort reception
   * outside the IRQ before any rearm. */
  uart_errors++;
  rx_failed = true;
  HAL_NVIC_DisableIRQ(USART3_IRQn);
}

bool app_base_io_owns_usart3(void)
{
  return true;
}

static void on_cmd_vel(float linear_mps, float angular_rps, void *ctx)
{
  (void)ctx;
  /* The drive core judges the command; in PR 1 it stays disabled. */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  (void)app_drive_set_command(linear_mps, angular_rps);
  __set_PRIMASK(primask);
}

static oamr_uros_snapshot_t snap;
#else
void app_base_io_uart_rx(UART_HandleTypeDef *huart)
{
  (void)huart;
}

void app_base_io_uart_error(UART_HandleTypeDef *huart)
{
  (void)huart;
}

bool app_base_io_owns_usart3(void)
{
  return false;
}
#endif

bool app_base_io_init(uint32_t reset_flags)
{
  static const oamr_reset_flag_definitions_t definitions = {
    .power_on = RCC_RSR_PORRSTF,
    .pin = RCC_RSR_PINRSTF,
    .software = RCC_RSR_SFTRSTF,
    .iwdg = RCC_RSR_IWDG1RSTF,
    .wwdg = RCC_RSR_WWDG1RSTF,
    .low_power = RCC_RSR_LPWRRSTF,
    .bor = RCC_RSR_BORRSTF,
    .other = RCC_RSR_CPURSTF | RCC_RSR_D1RSTF | RCC_RSR_D2RSTF
  };
  static const oamr_lift_link_config_t lift_cfg = {
    LIFT_HEARTBEAT_TIMEOUT_MS, LIFT_COUNTER_GAP_LIMIT, LIFT_COUNTER_RESYNC
  };
  oamr_reset_cause_t cause;

  reset_raw = reset_flags;
  reset_causes = 0U;
  if (oamr_reset_cause_decode(reset_flags, &definitions, &cause) == OAMR_STATUS_OK)
  {
    reset_causes = cause.causes;
  }
  (void)oamr_lift_link_init(&lift, &lift_cfg);
  /* boot_id: no RNG or persistent counter yet; the free-running cycle
   * counter at this point differs between boots only by chance.
   * TODO(Evans): boot counter in backup SRAM. */
  oamr_bs_builder_init(&builder, (uint32_t)(DWT->CYCCNT ^ reset_flags) | 1U);

#ifdef OAMR_BASE_UROS
  {
    static const oamr_uros_transport_t tr = { true, t_open, t_close, t_write, t_read, NULL };
    oamr_uros_config_t cfg;
    uint8_t i;
    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.node_name = "base_controller";
    cfg.controller_id = "stm32h723_base";
    cfg.firmware_version = OAMR_FIRMWARE_VERSION;
    cfg.status_period_ms = 100U;  /* 10 Hz, I8 */
    cfg.aux_period_ms = 200U;     /* 5 Hz */
    cfg.odom_period_ms = 1000U;   /* 1 Hz telemetry, independent of the drive tick */
    cfg.imu_period_ms = 0U;       /* no IMU on this board yet (H5) */
    cfg.range_period_ms = 500U;   /* 2 Hz per sensor on the lab serial link */
    cfg.ping_timeout_ms = 20;
    /* Range metadata. TF-Luna min 0.2 m is documented (TF-Luna datasheet, firmware owner notes);
     * the maxima and fields of view are not in the inputs and are left
     * unset, so those ranges publish NaN. TODO(Evans) from the datasheets. */
    for (i = 0U; i < OAMR_UROS_RANGE_COUNT; ++i)
    {
      cfg.range[i].min_range_m = 0.0F;
      cfg.range[i].max_range_m = 0.0F;
      cfg.range[i].field_of_view_rad = 0.0F;
      cfg.range[i].radiation_type = (i < 2U) ? 1U : 0U;
    }
    cfg.range[OAMR_UROS_RANGE_TOF_FRONT].min_range_m = 0.2F;
    cfg.range[OAMR_UROS_RANGE_TOF_REAR].min_range_m = 0.2F;
    cfg.on_cmd_vel = on_cmd_vel;
    if (!t_close(NULL) || !oamr_uros_app_init(&cfg, &tr))
    {
      return false;
    }
  }
#endif
#ifdef OAMR_BASE_UROS
  /* Drive and FDCAN polling preempt the XRCE thread. Let UART, CAN and
   * SysTick interrupts preempt drive service. */
  HAL_NVIC_SetPriority(PendSV_IRQn, (1U << __NVIC_PRIO_BITS) - 1U, 0U);
#endif
  initialised = true;
  return true;
}

void app_base_io_poll(void)
{
  oamr_can_frame_t frame;
  uint64_t now;

  if (!initialised)
  {
    return;
  }
  now = io_now_us();
  for (uint32_t n = 0U; n < 16U &&
       fdcan_adapter_receive(FDCAN_ADAPTER_FDCAN3, &frame) == OAMR_STATUS_OK; ++n)
  {
    (void)oamr_lift_link_rx(&lift, &frame, now);
  }
  oamr_lift_link_poll(&lift, now);
#ifdef OAMR_BASE_UROS
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
#endif
  drive_snapshot = *app_drive_status();
#ifdef OAMR_BASE_UROS
  __set_PRIMASK(primask);
#endif

#ifdef OAMR_BASE_UROS
  {
    const oamr_drive_status_t *d = &drive_snapshot;
    uint8_t i;
    (void)memset(&snap, 0, sizeof(snap));
    snap.now_us = now;
    if (oamr_uros_app_status_due(now))
    {
      oamr_bs_inputs_t in;
      fill_inputs(&in, now);
      oamr_bs_build_status(&builder, &in, &status);
      snap.status = &status;
    }
    if (oamr_uros_app_aux_due(now))
    {
      oamr_bs_build_aux(&builder, &lift, now, &aux);
      snap.aux = &aux;
    }
    snap.odom.valid = d->odometry_valid;
    snap.odom.stamp_us = d->odometry_sample_us;
    snap.odom.x_m = d->pose.x_m;
    snap.odom.y_m = d->pose.y_m;
    snap.odom.yaw_rad = d->pose.yaw_rad;
    snap.odom.twist_valid = d->measured_valid;
    snap.odom.linear_mps = d->measured.linear_mps;
    snap.odom.angular_rps = d->measured.angular_rps;
    for (i = 0U; i < 4U; ++i)
    {
      mb7060_sensor_status_t st;
      if (mb7060_sensor_status(i, &st) && st.available)
      {
        uint64_t age = tim13_age_us(st.timestamp_us);
        snap.range[OAMR_UROS_RANGE_US_FL + i].fresh = age <= RANGE_FRESH_US;
        snap.range[OAMR_UROS_RANGE_US_FL + i].range_m = (float)st.sample.range_cm * 0.01F;
        snap.range[OAMR_UROS_RANGE_US_FL + i].stamp_us = (now > age) ? (now - age) : 1U;
      }
    }
    for (i = 0U; i < 2U; ++i)
    {
      oamr_tfl_sample_t s;
      uint64_t stamp = 0U;
      if (sensor_dma_latest_tfluna((sensor_dma_channel_t)i, &s, &stamp))
      {
        uint64_t age = tick_age_us(stamp);
        snap.range[i].fresh = (stamp != 0U) && (age <= RANGE_FRESH_US);
        snap.range[i].range_m = (float)s.distance_mm * 0.001F;
        snap.range[i].stamp_us = (now > age) ? (now - age) : 1U;
      }
    }
#if defined(OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN_BUILD)
    bool connected = oamr_uros_app_connected();
#endif
    oamr_uros_app_step(&snap, 0U);
#if defined(OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN_BUILD)
    if (connected && !oamr_uros_app_connected())
    {
      app_drive_host_link_lost();
    }
#endif
  }
#else
  {
    /* No publisher: keep the records current at 10 Hz for the debugger and
     * for the Renode probe. */
    static uint64_t next_us;
    if (now >= next_us)
    {
      oamr_bs_inputs_t in;
      next_us = now + 100000U;
      fill_inputs(&in, now);
      oamr_bs_build_status(&builder, &in, &status);
      oamr_bs_build_aux(&builder, &lift, now, &aux);
    }
  }
#endif
}

const oamr_lift_link_t *app_base_io_lift(void)
{
  return &lift;
}

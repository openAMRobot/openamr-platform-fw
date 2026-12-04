/* Base status, CTL-017 receive and bounded auxiliary-only requests. */
#include "app_base_io.h"
#include "app_time.h"
#include "app_imu.h"

#include "app_drive.h"
#if defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD)
#include "app_drive_zd.h"
#endif
#include "fdcan_adapter.h"
#include "main.h"
#include "mb7060_sensor.h"
#include "oamr/reset_cause.h"
#include "sensor_dma.h"

#include <string.h>

#ifdef OAMR_BASE_UROS
#include "oamr/uros_app.h"
#include "oamr/uros_h723_serial.h"
#endif

/* D15 proposal: heartbeat timeout 300 ms, counter gap 3, resync 3.
 * TODO(Evans): confirm against the CTL-017 commissioning record. */
#define LIFT_HEARTBEAT_TIMEOUT_MS 300U
#define LIFT_COUNTER_GAP_LIMIT 3U
#define LIFT_COUNTER_RESYNC 3U
/* Freshness limits (firmware owner decision): IMU 20 ms, range 150 ms, command 200 ms (label only). */
#define RANGE_FRESH_US 150000U
#define COMMAND_TIMEOUT_MS 200U

extern FDCAN_HandleTypeDef hfdcan3;

static oamr_lift_link_t lift;
static oamr_lift_aux_t lift_aux;
static uint32_t aux_buffer;
static oamr_bs_builder_t builder;
static oamr_bs_status_t status;
static oamr_bs_aux_t aux;
static uint32_t reset_raw;
static uint32_t reset_causes;
static volatile bool initialised;
static oamr_drive_status_t drive_snapshot;
#if defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD)
static uint64_t zd_clock_origin_us;
#endif
static oamr_icm_sample_t imu_sample;
static oamr_bs_sensor_t imu_status;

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
  fdcan_adapter_poll(app_monotonic_us() / 1000U);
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

static uint64_t tim13_age_us(uint64_t stamp_us)
{
  uint64_t t = mb7060_sensor_now_us();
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
  in->imu = imu_status;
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
    range_input(&in->cliff[i], ok && (stamp != 0U), (now >= stamp ? now - stamp : UINT64_MAX));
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

#if defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD) && defined(OAMR_UROS_ZD)
static void on_cmd_vel_full(const double twist[6], void *ctx)
{
  (void)ctx;
  uint32_t basepri = __get_BASEPRI();
  __set_BASEPRI_MAX(((1U << __NVIC_PRIO_BITS) - 1U) << (8U - __NVIC_PRIO_BITS));
  app_drive_zd_cmd_vel(twist);
  __set_BASEPRI(basepri);
}

static void on_tune(const double twist[6], void *ctx)
{
  (void)ctx;
  uint32_t basepri = __get_BASEPRI();
  __set_BASEPRI_MAX(((1U << __NVIC_PRIO_BITS) - 1U) << (8U - __NVIC_PRIO_BITS));
  app_drive_zd_tune(twist);
  __set_BASEPRI(basepri);
}

static void on_enc_cal(const float *data, uint32_t n, void *ctx)
{
  (void)ctx;
  uint32_t basepri = __get_BASEPRI();
  __set_BASEPRI_MAX(((1U << __NVIC_PRIO_BITS) - 1U) << (8U - __NVIC_PRIO_BITS));
  app_drive_zd_enc_cal(data, n);
  __set_BASEPRI(basepri);
}
#endif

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

bool app_base_io_init(uint32_t reset_flags, uint64_t drive_init_us)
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

#if defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD)
  zd_clock_origin_us = drive_init_us;
#else
  (void)drive_init_us;
#endif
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
    cfg.status_period_ms = OAMR_H723_STATUS_PERIOD_MS;
    cfg.aux_period_ms = OAMR_H723_AUX_PERIOD_MS;
    cfg.odom_period_ms = OAMR_H723_ODOM_PERIOD_MS;
    cfg.imu_period_ms = OAMR_H723_IMU_PERIOD_MS;
    cfg.range_period_ms = OAMR_H723_RANGE_PERIOD_MS;
    cfg.ping_timeout_ms = 20;
    cfg.monotonic_us = app_monotonic_us;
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
#if defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD) && defined(OAMR_UROS_ZD)
    /* Option B lab topic set. Node name is this board's, not the Teensy's:
     * the lab host sees a different controller (USART3, 115200 baud). */
    cfg.controller_id = "stm32h723_base_zd";
    cfg.on_cmd_vel_full = on_cmd_vel_full;
    cfg.on_tune = on_tune;
    cfg.on_enc_cal = on_enc_cal;
    cfg.debug_period_ms = OAMR_H723_DEBUG_PERIOD_MS;
#endif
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

static bool aux_bus_ready(void)
{
  fdcan_adapter_diagnostics_t bus;
  return fdcan_adapter_diagnostics(FDCAN_ADAPTER_FDCAN3, &bus) &&
         bus.started && !bus.passive && !bus.bus_off;
}

static bool aux_submit(const oamr_can_frame_t *frame, void *ctx)
{
  (void)ctx;
  /* Keep the health check and admission together with respect to the CAN
   * error IRQ and PendSV. This HAL transmit call does not wait for the bus. */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  bool accepted = aux_bus_ready() && aux_buffer == 0U &&
                  fdcan_adapter_send_aux_frame(frame) == OAMR_STATUS_OK;
  if (accepted)
  {
    aux_buffer = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan3);
  }
  __set_PRIMASK(primask);
  return accepted;
}

static void aux_abort_stale(uint64_t now_us)
{
  if (aux_buffer != 0U)
  {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    aux_buffer &= hfdcan3.Instance->TXBRP;
    if (aux_buffer != 0U && (lift_aux.cancel_tx || !lift_aux.operational ||
        lift_aux.report.state == OAMR_LIFT_AUX_DROPPED ||
        lift_aux.report.state == OAMR_LIFT_AUX_UNCONFIRMED ||
        now_us - lift_aux.report.submitted_us > OAMR_LIFT_AUX_CONFIRM_MAX_AGE_US))
    {
      (void)HAL_FDCAN_AbortTxRequest(&hfdcan3, aux_buffer);
    }
    __set_PRIMASK(primask);
  }
}

bool app_base_io_request_aux(bool light_on, uint8_t duty, bool getac_enable)
{
  return initialised && aux_buffer == 0U && aux_bus_ready() &&
         oamr_lift_aux_request(&lift_aux, light_on, duty, getac_enable, app_monotonic_us());
}

oamr_lift_aux_report_t app_base_io_aux_report(void)
{
  return lift_aux.report;
}

static void build_aux_status(uint64_t now_us)
{
  oamr_bs_build_aux(&builder, &lift, now_us, &aux);
  aux.head_light_state = lift_aux.report.reported_valid
      ? (lift_aux.report.reported_light_on ? OAMR_BS_HEAD_LIGHT_ON : OAMR_BS_HEAD_LIGHT_OFF)
      : OAMR_BS_HEAD_LIGHT_UNKNOWN;
}

void app_base_io_poll(void)
{
  oamr_can_frame_t frame;
  uint64_t now;

  if (!initialised)
  {
    return;
  }
  app_imu_poll(app_monotonic_us());
  now = app_monotonic_us();
  oamr_lift_aux_set_bus(&lift_aux, aux_bus_ready(), now);
  oamr_lift_aux_step(&lift_aux, now, NULL, NULL);
  aux_abort_stale(now);
  for (uint32_t n = 0U; n < 16U &&
       fdcan_adapter_receive(FDCAN_ADAPTER_FDCAN3, &frame) == OAMR_STATUS_OK; ++n)
  {
    oamr_lift_rx_t event = oamr_lift_link_rx(&lift, &frame, frame.timestamp_us);
    oamr_lift_aux_observe(&lift_aux, &lift, event, frame.timestamp_us);
  }
  now = app_monotonic_us();
  oamr_lift_link_poll(&lift, now);
  oamr_lift_aux_set_bus(&lift_aux, aux_bus_ready(), now);
  oamr_lift_aux_step(&lift_aux, now, aux_submit, NULL);
  aux_abort_stale(now);
  imu_status = app_imu_snapshot(now, &imu_sample);
#ifdef OAMR_BASE_UROS
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
#endif
  drive_snapshot = *app_drive_status();
#ifdef OAMR_BASE_UROS
  __set_PRIMASK(primask);
#endif
#if defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD)
  /* Option B timestamps start at its own app_drive_init. Translate at the
   * shared boundary, preserving zero as the no-sample/no-command sentinel. */
  if (drive_snapshot.command_us != 0U)
  {
    drive_snapshot.command_us += zd_clock_origin_us - 1U;
  }
  if (drive_snapshot.odometry_sample_us != 0U)
  {
    drive_snapshot.odometry_sample_us += zd_clock_origin_us - 1U;
  }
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
      build_aux_status(now);
      snap.aux = &aux;
    }
    snap.imu.valid = imu_sample.valid;
    snap.imu.stamp_us = imu_sample.stamp_us;
    memcpy(snap.imu.gyro_rad_s, imu_sample.gyro_rad_s, sizeof(snap.imu.gyro_rad_s));
    memcpy(snap.imu.accel_m_s2, imu_sample.accel_m_s2, sizeof(snap.imu.accel_m_s2));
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
        uint64_t age = (now >= stamp ? now - stamp : UINT64_MAX);
        snap.range[i].fresh = (stamp != 0U) && (age <= RANGE_FRESH_US);
        snap.range[i].range_m = (float)s.distance_mm * 0.001F;
        snap.range[i].stamp_us = stamp;
      }
    }
#if defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD) && defined(OAMR_UROS_ZD)
    {
      oamr_zd_debug_t dbg;
      uint32_t basepri = __get_BASEPRI();
      __set_BASEPRI_MAX(((1U << __NVIC_PRIO_BITS) - 1U) << (8U - __NVIC_PRIO_BITS));
      app_drive_zd_debug(&dbg);
      __set_BASEPRI(basepri);
      snap.debug_valid = true;
      snap.debug_left.x = (double)dbg.wheel[0].target_rpm;
      snap.debug_left.y = (double)dbg.wheel[0].measured_rpm;
      snap.debug_left.z = (double)dbg.wheel[0].counts;
      snap.debug_right.x = (double)dbg.wheel[1].target_rpm;
      snap.debug_right.y = (double)dbg.wheel[1].measured_rpm;
      snap.debug_right.z = (double)dbg.wheel[1].counts;
      snap.debug_pwm.x = (double)dbg.pwm[0];
      snap.debug_pwm.y = (double)dbg.pwm[1];
      snap.debug_pwm.z = 0.0;
    }
#endif
    bool connected = oamr_uros_app_connected();
    oamr_uros_app_step(&snap, 0U);
    if (connected && !oamr_uros_app_connected())
    {
      oamr_lift_aux_cancel(&lift_aux);
      aux_abort_stale(app_monotonic_us());
#if defined(OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN_BUILD)
      app_drive_host_link_lost();
#endif
    }
#if defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD)
    uint32_t basepri = __get_BASEPRI();
    __set_BASEPRI_MAX(((1U << __NVIC_PRIO_BITS) - 1U) << (8U - __NVIC_PRIO_BITS));
    app_drive_zd_host_link(oamr_uros_app_connected());
    __set_BASEPRI(basepri);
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
      build_aux_status(now);
    }
  }
#endif
}

const oamr_lift_link_t *app_base_io_lift(void)
{
  return &lift;
}

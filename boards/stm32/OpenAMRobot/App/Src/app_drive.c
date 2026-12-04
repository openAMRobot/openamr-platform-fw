/* SPDX-License-Identifier: MIT */
/*
 * Drive integration for the zltech_canopen build profile (Option A).
 *
 * SAFETY STUB: no permit provider on main. The drive stays disabled until an
 * approved safety PR supplies one. The hook table pointer below is NULL, so
 * the control tick sends zero targets only and never asks for a CiA 402
 * state. Lane H (Evans) replaces APP_DRIVE_SAFETY_HOOKS with its provider.
 */
#include "app_drive.h"

#include "app_drive_can.h"
#include "fdcan_adapter.h"
#include "main.h"
#include "oamr/zlac_backend.h"
#include "oamr/zlac_profile_geometry.h"

#include <string.h>

#if !defined(OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN_BUILD)
#error "app_drive.c supports the zltech_canopen build profile only (cmake/oamr_drive_profile.cmake)"
#endif

/* Lane H provides this table in an approved safety PR. */
#define APP_DRIVE_SAFETY_HOOKS ((const oamr_drive_safety_hooks_t *)NULL)

/*
 * Robot configuration for Option A. Values marked TODO(Evans) have no
 * recorded value; the proposed value lets the image build and is never
 * reached while the permit is denied.
 */
static const oamr_drive_control_config_t robot_config = {
    .configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN,
    /* Option A geometry: oamr/zlac_profile_geometry.h (track 0.46 m, the
     * owner's measured lab track; loaded radius 0.098 m). */
    .geometry = {.wheel_radius_m = OAMR_ZLAC_WHEEL_LOADED_RADIUS_M, .track_m = OAMR_ZLAC_TRACK_M},
    .limits =
        {
            .max_linear_mps = OAMR_LINEAR_CEILING_MPS,
            .max_angular_rps = 1.0f,     /* TODO(Evans): proposed */
            .max_wheel_rim_mps = OAMR_LINEAR_CEILING_MPS,
            .linear_accel_mps2 = 0.5f,   /* TODO(Evans): proposed */
            .linear_decel_mps2 = 1.5f,   /* travel deceleration (hardware facts) */
            .angular_accel_rps2 = 2.0f,  /* TODO(Evans): proposed */
            .angular_decel_rps2 = 3.0f,  /* TODO(Evans): proposed */
        },
    .odometry =
        {
            .geometry = {.wheel_radius_m = OAMR_ZLAC_WHEEL_LOADED_RADIUS_M,
                         .track_m = OAMR_ZLAC_TRACK_M},
            .counts_per_rev = 16384.0f,  /* TODO(Evans): 6064h counts per wheel rev, bench */
            .max_delta_counts = 16384u,  /* one revolution per sample at most */
        },
};

static uint64_t control_tick_us;
static uint64_t now_us(void);

static uint64_t submission_us(void *ctx)
{
  (void)ctx;
  return now_us();
}

static const oamr_zlac_config_t zlac_config = {
    .node_id = 1U,       /* hardware fact H2 */
    .left_sign = 1,      /* TODO(Evans): wheels-up bench */
    .right_sign = -1,    /* TODO(Evans): wheels-up bench (mirrored motor assumed) */
    .units = {.target_divisor = 1U, /* TODO(Evans): 2026h ruling; 1 = 1 r/min */
              .feedback_divisor = 10U, /* 606Ch in 0.1 r/min */
              .max_target_rpm = 1000.0f},
    .sdo_timeout_us = 50000U,          /* TODO(Evans): proposed */
    .sdo_retries = 0U,
    .sdo_late_guard_us = 0U,
    .readback_max_age_us = 5000000U,   /* TODO(Evans): proposed */
    .heartbeat_timeout_us = 300000U,   /* D-24 proposal: 3 x 100 ms */
    .feedback_max_age_us = 60000U,     /* 3 x 20 ms TPDO event timer */
    .max_feedback_rpm = 1100.0f,
    .send = app_drive_can_send,
    .send_ctx = &control_tick_us,
    .submission_us = submission_us,
    .ordered_tx_ready = app_drive_can_ordered_ready,
};

static oamr_zlac_backend_t backend;
static oamr_drive_control_t control;
static app_drive_counters_t counters;
static uint32_t last_tick_ms;
static bool initialised;
static uint64_t time_base_us;
static uint32_t last_ms;

static uint64_t now_us(void)
{
  uint32_t ms = HAL_GetTick();
  time_base_us += (uint64_t)(uint32_t)(ms - last_ms) * 1000U;
  last_ms = ms;
  return time_base_us + 1U; /* never 0: 0 means "no command" */
}

static void cycle_counter_start(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void app_drive_init(void)
{
  oamr_drive_backend_t be = {&oamr_zlac_backend_ops, &backend};

  last_ms = HAL_GetTick();
  time_base_us = 0U;
  memset(&counters, 0, sizeof(counters));
  cycle_counter_start();
  app_drive_can_init();
  (void)oamr_drive_control_init(&control, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &robot_config, be,
                                &zlac_config, APP_DRIVE_SAFETY_HOOKS, now_us());
  last_tick_ms = HAL_GetTick();
  initialised = true;
}

void app_drive_tick(void)
{
  oamr_co_frame_t frame;
  uint32_t ms;
  uint64_t t;
  uint32_t start;
  uint32_t cycles;
  uint32_t capture_ms;
  uint32_t session_generation;
  bool allowed;

  if (!initialised)
  {
    return;
  }
  session_generation = backend.session_generation;
  t = now_us();
  fdcan_adapter_diagnostics_t bus = {0};
  (void)fdcan_adapter_diagnostics(FDCAN_ADAPTER_FDCAN1, &bus);
  oamr_zlac_backend_set_bus_off(&backend, bus.bus_off, t);
  bool admission_failed = app_drive_can_tx_failed(t);
  oamr_zlac_backend_set_transport_health(&backend, !bus.started, bus.passive, admission_failed);
  if (!bus.started || bus.passive || admission_failed || bus.bus_off)
  {
    oamr_drive_control_invalidate_command(&control);
    app_drive_can_new_session();
  }
  for (uint32_t n = 0U; n < 16U && app_drive_can_receive(&frame, &capture_ms); ++n)
  {
    t = now_us();
    /* Unsigned subtraction handles the HAL tick rollover. The 16-frame
     * software queue cannot identify a stamp held for an entire tick wrap. */
    uint64_t age_us = (uint64_t)(uint32_t)(last_ms - capture_ms) * UINT64_C(1000);
    uint64_t capture_us = t > age_us ? t - age_us : 0U;
    if (capture_us != 0U && oamr_zlac_backend_on_frame(&backend, &frame, capture_us))
    {
      counters.frames_received++;
    }
    else
    {
      counters.frames_ignored++;
    }
  }
  if (session_generation != backend.session_generation)
  {
    app_drive_can_new_session();
    oamr_drive_control_invalidate_command(&control);
  }
  t = now_us();
  allowed = false;
  if (app_drive_can_has_nonzero() || control.status.state == OAMR_DRIVE_STATE_TARGETS_PASSED)
  {
    allowed = oamr_drive_control_target_allowed(&control, t);
    if (!allowed && control.have_command)
    {
      oamr_drive_control_invalidate_command(&control);
      app_drive_can_stop();
    }
  }
  app_drive_can_flush(t, allowed);
  ms = HAL_GetTick();
  if ((uint32_t)(ms - last_tick_ms) < APP_DRIVE_TICK_MS)
  {
    return;
  }
  if ((uint32_t)(ms - last_tick_ms) >= 2U * APP_DRIVE_TICK_MS)
  {
    counters.tick_overruns++;
  }
  last_tick_ms = ms;
  start = DWT->CYCCNT;
  control_tick_us = t;
  (void)oamr_drive_control_tick(&control, t);
  cycles = DWT->CYCCNT - start;
  if (SystemCoreClock >= 1000000U)
  {
    uint32_t us = cycles / (SystemCoreClock / 1000000U);
    if (us > counters.max_tick_us)
    {
      counters.max_tick_us = us;
    }
  }
  t = now_us();
  app_drive_can_flush(t, oamr_drive_control_target_allowed(&control, t));
  counters.ticks++;
  counters.tx_blocked = app_drive_can_tx_blocked();
  counters.tx_errors = app_drive_can_tx_errors();
}

bool app_drive_set_command(float linear_mps, float angular_rps)
{
  oamr_twist_t twist;

  if (!initialised)
  {
    return false;
  }
  twist.linear_mps = linear_mps;
  twist.angular_rps = angular_rps;
  return oamr_drive_control_set_command(&control, &twist, now_us()) == OAMR_STATUS_OK;
}

void app_drive_host_link_lost(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  oamr_drive_control_invalidate_command(&control);
  app_drive_can_stop();
  __set_PRIMASK(primask);
}

const oamr_drive_status_t *app_drive_status(void)
{
  return oamr_drive_control_status(&control);
}

const app_drive_counters_t *app_drive_counters(void)
{
  return &counters;
}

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
#include "main.h"
#include "oamr/zlac_backend.h"
#if defined(OAMR_SAFETY_BASE_BUILD)
#include "app_safety.h" /* lane H draft, see app_safety.h */
#endif

#include <string.h>

#if !defined(OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN_BUILD)
#error "app_drive.c supports the zltech_canopen build profile only (cmake/oamr_drive_profile.cmake)"
#endif

/* Lane H provides this table in an approved safety PR. With
 * -DOAMR_SAFETY_BASE=ON it comes from app_safety_init(), which returns NULL
 * unless -DOAMR_SAFETY_MOTION_ENABLE=ON as well. */
#if !defined(OAMR_SAFETY_BASE_BUILD)
#define APP_DRIVE_SAFETY_HOOKS ((const oamr_drive_safety_hooks_t *)NULL)
#endif

/*
 * Robot configuration for Option A. Values marked TODO(Evans) have no
 * recorded value; the proposed value lets the image build and is never
 * reached while the permit is denied.
 */
static const oamr_drive_control_config_t robot_config = {
    .configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN,
    /* Loaded radius 0.098 m (fw3-drive-a hardware). Track 0.400 m from
     * openamr-platform-sw robo_urdf.urdf.xacro lines 394-398 and 437-441
     * (y = +-0.200, a placeholder); the Gate A unit measured 0.46 m.
     * TODO(Evans): DRIVE-TRACK decision. */
    .geometry = {.wheel_radius_m = 0.098f, .track_m = 0.400f},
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
            .geometry = {.wheel_radius_m = 0.098f, .track_m = 0.400f},
            .counts_per_rev = 16384.0f,  /* TODO(Evans): 6064h counts per wheel rev, bench */
            .max_delta_counts = 16384u,  /* one revolution per sample at most */
        },
};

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
    .send_ctx = NULL,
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
#if defined(OAMR_SAFETY_BASE_BUILD)
  /* The safety module keeps only the backend's address (shared SDO channel);
   * hooks are NULL unless motion is enabled at build time. */
  (void)oamr_drive_control_init(&control, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &robot_config, be,
                                &zlac_config, app_safety_init(&backend, now_us()), now_us());
#else
  (void)oamr_drive_control_init(&control, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &robot_config, be,
                                &zlac_config, APP_DRIVE_SAFETY_HOOKS, now_us());
#endif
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

  if (!initialised)
  {
    return;
  }
  t = now_us();
  while (app_drive_can_receive(&frame))
  {
#if defined(OAMR_SAFETY_BASE_BUILD)
    if (app_safety_on_frame(&frame, t))
    {
      counters.frames_received++;
      continue;
    }
#endif
    if (oamr_zlac_backend_on_frame(&backend, &frame, t))
    {
      counters.frames_received++;
    }
    else
    {
      counters.frames_ignored++;
    }
  }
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
  oamr_zlac_backend_set_bus_off(&backend, app_drive_can_bus_off(), t);
#if defined(OAMR_SAFETY_BASE_BUILD)
  app_safety_tick(t);
#endif
  (void)oamr_drive_control_tick(&control, t);
#if defined(OAMR_SAFETY_BASE_BUILD)
  app_safety_tick_complete(); /* IWDG feed: only after a complete tick */
#endif
  cycles = DWT->CYCCNT - start;
  if (SystemCoreClock >= 1000000U)
  {
    uint32_t us = cycles / (SystemCoreClock / 1000000U);
    if (us > counters.max_tick_us)
    {
      counters.max_tick_us = us;
    }
  }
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

const oamr_drive_status_t *app_drive_status(void)
{
  return oamr_drive_control_status(&control);
}

const app_drive_counters_t *app_drive_counters(void)
{
  return &counters;
}

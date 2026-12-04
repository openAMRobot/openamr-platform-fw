/* SPDX-License-Identifier: MIT */
/*
 * Drive integration for the zd_pwm_encoder build profile (Option B).
 *
 * SAFETY STUB: no permit provider. The hook table is NULL, so the drive core
 * holds NO_PROVIDER inhibit and every wheel target is zero. The output
 * adapter starts disabled and nothing in this file enables it; on top of
 * that the image uses the no-output adapter because the ZBLD output pins are
 * not released (app_zd_board.h). Lane H (Evans) supplies the provider and
 * the enable boundary.
 *
 * Readiness: the app-init result, the encoder source and its readiness, the
 * observation freshness, the output adapter state and the permit are kept
 * apart in app_zd_readiness and in app_drive_zd_readiness().
 */
#include "app_drive.h"
#include "app_drive_zd.h"

#include "app_zd_board.h"
#include "app_zd_mailbox.h"
#include "main.h"
#include "oamr/zd_app.h"

#include <math.h>
#include <string.h>

#if !defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD)
#error "app_drive_zd.c supports the zd_pwm_encoder build profile only"
#endif

#define APP_DRIVE_SAFETY_HOOKS ((const oamr_drive_safety_hooks_t *)NULL)

volatile app_zd_mailbox_t app_zd_mailbox __attribute__((used));
/* Readiness block next to the mailbox (debugger and Renode read it by
 * symbol). Separate fields, never folded into one flag. */
volatile app_zd_readiness_block_t app_zd_readiness __attribute__((used));

static oamr_zd_app_t zd;
static oamr_status_t zd_init_status;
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

#if defined(OAMR_ZD_FAKE_COUNTERS)
static bool fake_counter(void *ctx, uint8_t wheel, uint32_t *raw)
{
  (void)ctx;
  if ((wheel > 1U) || (raw == NULL))
  {
    return false;
  }
  *raw = app_zd_mailbox.fake_raw[wheel];
  return true;
}
#define APP_ZD_READ_COUNTER fake_counter
#else
#define APP_ZD_READ_COUNTER app_zd_read_counter
#endif

static void log_sink(void *ctx, const oamr_zd_log_entry_t *e)
{
  volatile app_zd_mailbox_entry_t *m;
  (void)ctx;
  m = &app_zd_mailbox.log[app_zd_mailbox.log_total % APP_ZD_MAILBOX_LOG];
  m->at_ms = (uint32_t)(e->at_us / 1000U);
  m->event = e->event;
  m->wheel = e->wheel;
  m->dir = e->dir;
  m->compare = e->compare;
  app_zd_mailbox.log_total++;
  if (e->event < 8U)
  {
    app_zd_mailbox.log_by_event[e->event]++;
  }
}

static int32_t mrpm(float rpm)
{
  if (!isfinite(rpm) || (fabsf(rpm) > 2.0e6F))
  {
    return 0;
  }
  return (int32_t)(rpm * 1000.0F);
}

static void readiness_update(void)
{
  oamr_zd_readiness_t r;
  uint8_t w;
  oamr_zd_app_readiness(&zd, zd.backend.sample_us, &r);
  app_zd_readiness.magic = APP_ZD_READINESS_MAGIC;
  app_zd_readiness.init_status = (uint32_t)zd_init_status;
  app_zd_readiness.app_init_ok = r.app_init_ok ? 1U : 0U;
  app_zd_readiness.encoder_source = (uint32_t)r.encoder_source;
  app_zd_readiness.encoder_source_ready = r.encoder_source_ready ? 1U : 0U;
  app_zd_readiness.encoders_ready = r.encoders_ready ? 1U : 0U;
  for (w = 0U; w < 2U; ++w)
  {
    app_zd_readiness.observation_fresh[w] = r.observation_fresh[w] ? 1U : 0U;
    app_zd_readiness.observation_age_ms[w] =
        (r.observation_age_us[w] / 1000U > 0xFFFFFFFEU) ? 0xFFFFFFFFU
                                                        : (uint32_t)(r.observation_age_us[w] / 1000U);
    app_zd_readiness.encoder_suspect[w] = r.encoder_suspect[w];
  }
  app_zd_readiness.output_state = (uint32_t)r.output_state;
  app_zd_readiness.output_real = r.output_real ? 1U : 0U;
  app_zd_readiness.outputs_enabled = r.outputs_enabled ? 1U : 0U;
  app_zd_readiness.permit_present = r.permit_present ? 1U : 0U;
  app_zd_readiness.permit_granted = r.permit_granted ? 1U : 0U;
}

static void mailbox_update(void)
{
  const oamr_drive_status_t *st = oamr_drive_control_status(&zd.ctl);
  const oamr_zd_backend_status_t *b = oamr_zd_backend_status(&zd.backend);
  uint8_t w;

  app_zd_mailbox.ticks = counters.ticks;
  app_zd_mailbox.tick_overruns = counters.tick_overruns;
  app_zd_mailbox.max_tick_us = counters.max_tick_us;
  app_zd_mailbox.inhibit = st->inhibit;
  app_zd_mailbox.state = (uint32_t)st->state;
  app_zd_mailbox.outputs_enabled = zd.backend.out.enabled ? 1U : 0U;
  app_zd_mailbox.real_output = zd.real_output ? 1U : 0U;
  for (w = 0U; w < 2U; ++w)
  {
    app_zd_mailbox.position[w] = b->position[w];
    app_zd_mailbox.measured_mrpm[w] = mrpm(b->measured_rpm[w]);
    app_zd_mailbox.target_mrpm[w] = mrpm(b->target_rpm[w]);
    app_zd_mailbox.jumps[w] = zd.backend.quad[w].jumps;
  }
  app_zd_mailbox.host_ups = zd.n.host_ups;
  app_zd_mailbox.host_downs = zd.n.host_downs;
  app_zd_mailbox.cmd_accepted = zd.n.cmd_accepted;
  app_zd_mailbox.cmd_rejected = zd.n.cmd_rejected;
  app_zd_mailbox.cmd_stale = zd.n.cmd_stale_events;
  app_zd_mailbox.counter_read_failures = b->counter_read_failures;
  readiness_update();
}

void app_drive_init(void)
{
  oamr_zd_output_ops_t real;
  bool have_real;
  bool enc_ok;
  uint32_t period;

  (void)memset((void *)&app_zd_mailbox, 0, sizeof(app_zd_mailbox));
  app_zd_mailbox.magic = APP_ZD_MAILBOX_MAGIC;
  app_zd_mailbox.version = 1U;
#if defined(OAMR_ZD_FAKE_COUNTERS)
  app_zd_mailbox.fake_counters = 1U;
#endif
  last_ms = HAL_GetTick();
  time_base_us = 0U;
  (void)memset(&counters, 0, sizeof(counters));
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  (void)memset((void *)&app_zd_readiness, 0, sizeof(app_zd_readiness));
  enc_ok = app_zd_encoders_init();
  app_zd_mailbox.encoders_ready = enc_ok ? 1U : 0U;
  period = app_zd_pwm_period();
  app_zd_mailbox.pwm_period = period;
  /* Stub: returns false in every image (pins and conditioning not
   * released); the no-output adapter is then used. */
  have_real = app_zd_real_output_init(&real);
  /* zd.log is set up by oamr_zd_app_init; the sink is attached after. The
   * result is kept and reported: anything but OK leaves the output
   * NOT_READY and the drive core inhibited. */
  zd_init_status = oamr_zd_app_init(&zd, APP_ZD_READ_COUNTER, NULL, have_real ? &real : NULL,
                                    period, APP_DRIVE_SAFETY_HOOKS, now_us());
#if defined(OAMR_ZD_FAKE_COUNTERS)
  oamr_zd_app_set_encoder_source(&zd, OAMR_ZD_ENC_SOURCE_FAKE, true);
#else
  oamr_zd_app_set_encoder_source(&zd, OAMR_ZD_ENC_SOURCE_REAL, enc_ok);
#endif
  zd.log.sink = log_sink;
  /* Replay what was logged before the sink existed (BOOT, DISABLE). */
  {
    uint32_t i;
    oamr_zd_log_entry_t e;
    for (i = zd.log.total; i > 0U; --i)
    {
      if (oamr_zd_output_log_get(&zd.log, i - 1U, &e))
      {
        log_sink(NULL, &e);
      }
    }
  }
  app_zd_mailbox.command_timeout_us = (uint32_t)zd.backend_cfg.command_timeout_us;
  last_tick_ms = HAL_GetTick();
  initialised = true;
  mailbox_update();
}

void app_drive_tick(void)
{
  uint32_t ms;
  uint32_t start;
  uint32_t cycles;

  if (!initialised)
  {
    return;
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
  (void)oamr_zd_app_tick(&zd, now_us());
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
  mailbox_update();
}

bool app_drive_set_command(float linear_mps, float angular_rps)
{
  if (!initialised)
  {
    return false;
  }
  return oamr_zd_app_cmd_vel(&zd, (double)linear_mps, 0.0, 0.0, 0.0, 0.0, (double)angular_rps,
                             now_us()) == OAMR_ZD_CMD_ACCEPTED;
}

const oamr_drive_status_t *app_drive_status(void)
{
  return oamr_drive_control_status(&zd.ctl);
}

const app_drive_counters_t *app_drive_counters(void)
{
  return &counters;
}

/* ---- Option B extras for the micro-ROS glue (app_drive_zd.h) ---- */

void app_drive_zd_cmd_vel(const double twist[6])
{
  if (initialised && (twist != NULL))
  {
    (void)oamr_zd_app_cmd_vel(&zd, twist[0], twist[1], twist[2], twist[3], twist[4], twist[5],
                              now_us());
  }
}

void app_drive_zd_tune(const double twist[6])
{
  if (initialised && (twist != NULL))
  {
    (void)oamr_zd_app_tune(&zd, twist[0], twist[1], twist[2], twist[3], twist[4], twist[5]);
  }
}

void app_drive_zd_enc_cal(const float *data, uint32_t n)
{
  if (initialised)
  {
    (void)oamr_zd_app_enc_cal(&zd, data, n);
  }
}

void app_drive_zd_host_link(bool up)
{
  if (initialised)
  {
    oamr_zd_app_host_link(&zd, up, now_us());
  }
}

void app_drive_zd_debug(oamr_zd_debug_t *debug)
{
  oamr_zd_app_debug(&zd, debug);
}

void app_drive_zd_readiness(oamr_zd_readiness_t *ready)
{
  oamr_zd_app_readiness(&zd, zd.backend.sample_us, ready);
}

void app_drive_zd_odom(oamr_zd_odom_t *odom)
{
  oamr_zd_app_odom(&zd, odom);
}

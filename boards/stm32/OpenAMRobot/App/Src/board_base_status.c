/* SPDX-License-Identifier: MIT */
#include "board_clock.h"
#include "board_base_status.h"

#include "board_boot.h"
#include "board_lift.h"
#include "board_motion.h"
#include "main.h"
#include "oamr_base_config.h"

#include <string.h>

volatile uint32_t board_base_record[BOARD_BASE_REC_WORDS];

/* The state survives a reset that keeps power: the linker script keeps .noinit out of the zeroed .bss. At power-up the SRAM holds whatever it powered up with. */
__attribute__((section(".noinit"))) static oamr_boot_id_state_t boot_state;
__attribute__((section(".noinit"))) static uint32_t boot_ram_pattern[8];

static uint32_t boot_id;
static oamr_base_status_ctx_t ctx;
static oamr_base_status_t status;
static oamr_base_aux_t aux;
static oamr_base_pacer_t status_pacer;
static oamr_base_pacer_t aux_pacer;
static oamr_base_stopped_t stopped;
static uint32_t last_epoch;
static bool status_pending;
static bool aux_pending;
static uint32_t status_dropped;
static uint32_t aux_dropped;
static uint32_t status_fills;
static uint32_t aux_fills;
static uint32_t status_published;
static uint32_t aux_published;
static uint32_t status_overwritten;
static uint32_t aux_overwritten;
static uint64_t last_fill_us;

static void make_boot_id(void)
{
  const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE;
  const uint32_t id[3] = {uid[0], uid[1], uid[2]};
  uint32_t pattern[8];
  uint32_t i;

  for (i = 0U; i < 8U; ++i)
  {
    pattern[i] = boot_ram_pattern[i];
  }
  boot_id = oamr_boot_id_next(&boot_state, pattern, id, board_reset_log.raw_flags);
}

void board_base_status_init(uint64_t now_us)
{
  (void)now_us;
  make_boot_id();
  oamr_base_status_ctx_init(&ctx);
  (void)memset(&status, 0, sizeof(status));
  (void)memset(&aux, 0, sizeof(aux));
  oamr_base_pacer_init(&status_pacer, (uint64_t)OAMR_BASE_STATUS_PERIOD_MS * UINT64_C(1000));
  oamr_base_pacer_init(&aux_pacer, (uint64_t)OAMR_BASE_AUX_PERIOD_MS * UINT64_C(1000));
  oamr_base_stopped_init(&stopped, (float)OAMR_BASE_STOPPED_RPM_X100_VALUE * 0.01f, (uint64_t)OAMR_BASE_STOPPED_HOLD_MS_VALUE * UINT64_C(1000));
  board_base_record[BOARD_BASE_REC_MAGIC] = BOARD_BASE_RECORD_MAGIC;
  board_base_record[BOARD_BASE_REC_VERSION] = BOARD_BASE_RECORD_VERSION;
  board_base_record[BOARD_BASE_REC_BOOT_ID] = boot_id;
}

static uint8_t reset_cause_for_message(void)
{
  /* BaseStatus.RESET_CAUSE_*: 1 power-on, 2 brown-out, 3 watchdog, 4 software, 5 pin; 0 unknown (window watchdog and low power have no value there). */
  switch (board_boot_reset_record()->cause)
  {
  case OAMR_RESET_POWER_ON:
    return 1U;
  case OAMR_RESET_BROWN_OUT:
    return 2U;
  case OAMR_RESET_WATCHDOG:
  case OAMR_RESET_WINDOW_WATCHDOG:
    return 3U;
  case OAMR_RESET_SOFTWARE:
    return 4U;
  case OAMR_RESET_PIN:
    return 5U;
  case OAMR_RESET_LOW_POWER:
  case OAMR_RESET_UNKNOWN:
  default:
    return 0U;
  }
}

void board_base_status_poll(uint64_t now_us)
{
  oamr_base_obs_t obs = *board_motion_obs();
  uint32_t seq = 0U;

  obs.now_us = now_us;
  obs.boot_id = boot_id;
  obs.reset_cause = reset_cause_for_message();
  obs.reset_flags_raw = board_boot_reset_record()->raw_flags;
  if (board_clock_epoch() != last_epoch)
  {
    last_epoch = board_clock_epoch();
    oamr_base_stopped_reset(&stopped); /* a discontinuity of the clock: the hold that was running proves nothing */
  }
  {
    /* The lift permit of lane H, as of the last pass of the permit producer (it runs after this function in the loop: one pass old at most). */
    oamr_lift_aux_t lift;

    if (board_lift_aux(&lift))
    {
      obs.lift_permit = lift.permit ? (uint8_t)OAMR_OBS_YES : (uint8_t)OAMR_OBS_NO; /* a running producer reports YES or NO, never UNKNOWN */
      obs.lift_permit_reason_code = lift.reason_code;
      obs.lift_permit_max_age_ms = lift.max_age_ms;
    }
  }
  (void)oamr_base_stopped_update(&stopped, now_us, obs.feedback_valid, obs.left_rpm, obs.right_rpm);

  if (oamr_base_pacer_due(&status_pacer, now_us, &seq))
  {
    status.sequence = seq;
    oamr_base_status_fill(&ctx, &obs, &status);
    if (status_pending)
    {
      status_overwritten++;
    }
    status_pending = true;
    status_fills++;
    last_fill_us = now_us;
  }
  if (oamr_base_pacer_due(&aux_pacer, now_us, &seq))
  {
    aux.sequence = seq;
    oamr_base_aux_fill(&obs, &aux);
    if (aux_pending)
    {
      aux_overwritten++;
    }
    aux_pending = true;
    aux_fills++;
  }

  board_base_record[BOARD_BASE_REC_STATUS_SEQ] = status.sequence;
  board_base_record[BOARD_BASE_REC_AUX_SEQ] = aux.sequence;
  board_base_record[BOARD_BASE_REC_STATUS_FILLS] = status_fills;
  board_base_record[BOARD_BASE_REC_AUX_FILLS] = aux_fills;
  board_base_record[BOARD_BASE_REC_STATUS_PUBLISHED] = status_published;
  board_base_record[BOARD_BASE_REC_AUX_PUBLISHED] = aux_published;
  board_base_record[BOARD_BASE_REC_STATE] = status.state;
  board_base_record[BOARD_BASE_REC_OPERATING_STATE] = status.operating_state;
  board_base_record[BOARD_BASE_REC_REASON_MASK] = status.reason_mask;
  board_base_record[BOARD_BASE_REC_N_FAULTS] = status.n_faults;
  board_base_record[BOARD_BASE_REC_FIRST_REASON] = status.first_reason;
  board_base_record[BOARD_BASE_REC_STOPPED] = stopped.stopped ? 1U : 0U;
  board_base_record[BOARD_BASE_REC_SAFETY_OK] = status.safety_ok;
  board_base_record[BOARD_BASE_REC_LAST_FILL_US_LO] = (uint32_t)(last_fill_us & 0xFFFFFFFFU);
  board_base_record[BOARD_BASE_REC_LAST_FILL_US_HI] = (uint32_t)(last_fill_us >> 32);
  board_base_record[BOARD_BASE_REC_LIFT_PERMIT] = aux.lift_permit;
  board_base_record[BOARD_BASE_REC_LIFT_REASON] = aux.lift_permit_reason_code;
  board_base_record[BOARD_BASE_REC_LIFT_MAX_AGE] = aux.lift_permit_max_age_ms;
  board_base_record[BOARD_BASE_REC_STATUS_PENDING] = status_pending ? 1U : 0U;
  board_base_record[BOARD_BASE_REC_AUX_PENDING] = aux_pending ? 1U : 0U;
  board_base_record[BOARD_BASE_REC_STATUS_OVERWRITTEN] = status_overwritten;
  board_base_record[BOARD_BASE_REC_AUX_OVERWRITTEN] = aux_overwritten;
}

uint32_t board_base_boot_id(void)
{
  return boot_id;
}

const oamr_base_status_t *board_base_status_msg(void)
{
  return &status;
}

const oamr_base_aux_t *board_base_aux_msg(void)
{
  return &aux;
}

bool board_base_status_pending(void)
{
  return status_pending;
}

bool board_base_aux_pending(void)
{
  return aux_pending;
}

void board_base_status_drop_pending(void)
{
  if (status_pending)
  {
    status_pending = false;
    status_dropped++;
  }
  if (aux_pending)
  {
    aux_pending = false;
    aux_dropped++;
  }
  board_base_record[BOARD_BASE_REC_STATUS_PENDING] = 0U;
  board_base_record[BOARD_BASE_REC_AUX_PENDING] = 0U;
  board_base_record[BOARD_BASE_REC_STATUS_DROPPED] = status_dropped;
  board_base_record[BOARD_BASE_REC_AUX_DROPPED] = aux_dropped;
}

void board_base_status_published(void)
{
  status_pending = false;
  status_published++;
}

void board_base_aux_published(void)
{
  aux_pending = false;
  aux_published++;
}

bool board_base_stopped(void)
{
  return stopped.stopped;
}

bool board_base_stopped_below(void)
{
  return stopped.below_since_us != 0U;
}

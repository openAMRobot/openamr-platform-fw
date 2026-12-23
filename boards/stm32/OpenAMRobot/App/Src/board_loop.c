/* SPDX-License-Identifier: MIT */
#include "board_loop.h"

#include "board_clock.h"
#include "board_debug.h"
#include "board_io.h"
#include "board_sense.h"
#include "board_watchdog.h"
#include "main.h"
#include "oamr/loop_gate.h"
#include "oamr_board_config.h"

static oamr_loop_gate_t gate;
static uint64_t last_sense_us;
static bool sense_taken;
static uint32_t last_epoch;
static bool time_valid;

void board_loop_init(void)
{
  oamr_loop_gate_init(&gate, OAMR_LOOP_REQUIRED_CHECKS);
  board_io_init();
  last_epoch = board_clock_epoch();
  time_valid = false;
}

bool board_loop_time_valid(void)
{
  return time_valid;
}

void board_loop_pass(void)
{
  uint64_t now_us = 0U;
  bool inputs_ok = false;
  bool sense_ok = false;
  oamr_tick_status_t status;
  bool clock_ok;

  oamr_loop_gate_begin(&gate);
  board_debug_poll(); /* Debug build only: a forced stall happens before any check or refresh */

  status = board_clock_now_us(&now_us);
  clock_ok = board_clock_usable(status);
  time_valid = clock_ok;
  oamr_loop_gate_report(&gate, OAMR_LOOP_CHECK_CLOCK, clock_ok);

  if (clock_ok)
  {
    if (board_clock_epoch() != last_epoch)
    {
      /* The clock had a discontinuity: times kept so far prove nothing. */
      last_epoch = board_clock_epoch();
      board_io_reset();
    }
    inputs_ok = board_io_poll(now_us);
    if (!sense_taken || (now_us - last_sense_us) >= ((uint64_t)OAMR_SENSE_PERIOD_MS * UINT64_C(1000)))
    {
      (void)board_sense_sample(now_us);
      last_sense_us = now_us;
      sense_taken = true;
    }
    sense_ok = board_sense_fresh(now_us);
  }
  else
  {
    /* No trustworthy time (a disagreement, or the latched cumulative failure):
     * the debounced inputs and the last A/M reading were aged against it, so
     * they prove nothing. The gate is already failed; a clock that recovers
     * starts from unknown inputs and a fresh reading. */
    board_io_reset();
    board_sense_invalidate();
    sense_taken = false;
  }
  oamr_loop_gate_report(&gate, OAMR_LOOP_CHECK_INPUTS, inputs_ok);
  oamr_loop_gate_report(&gate, OAMR_LOOP_CHECK_SENSE, sense_ok);

  /* Last step of the pass: thread mode only, and only after every check above, and only on NEW checked
   * progress of the clock (board_clock_take_progress), so that an old proof cannot keep feeding the
   * independent watchdog while both TIM13 and the HAL tick stand still. The switch from the boot period to the
   * run period is a separate, intentional reload (board_watchdog_switch_to_run), not a refresh by the loop. */
  if (oamr_loop_gate_may_refresh(&gate) && board_clock_take_progress())
  {
    (void)board_watchdog_refresh();
  }
}

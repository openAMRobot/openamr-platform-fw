/* SPDX-License-Identifier: MIT */
#include "board_debug.h"

#ifdef DEBUG

#include "main.h"

#include <stdint.h>

/* Set from the debugger to force a main-loop stall (see board_debug.h). */
volatile uint32_t board_debug_stall_request;

/* Init time in ms (HAL tick), valid once board_debug_mark_init_end() has run. */
volatile uint32_t board_debug_init_time_ms;
static uint32_t init_start_tick;

void board_debug_poll(void)
{
  if (board_debug_stall_request != 0U)
  {
    board_debug_stall_request = 0U;
    for (;;)
    {
      /* Stalled on purpose: no check and no refresh. */
      __asm volatile("nop");
    }
  }
}

void board_debug_mark_init_start(void)
{
  init_start_tick = HAL_GetTick();
}

void board_debug_mark_init_end(void)
{
  board_debug_init_time_ms = HAL_GetTick() - init_start_tick;
}

#else

/* An empty translation unit is not allowed by ISO C. */
typedef int board_debug_release_placeholder_t;

#endif /* DEBUG */

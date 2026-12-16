/* SPDX-License-Identifier: MIT */
#include "board_debug.h"

#ifdef DEBUG

#include <stdint.h>

/* Set from the debugger to force a main-loop stall (see board_debug.h). */
volatile uint32_t board_debug_stall_request;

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

#else

/* An empty translation unit is not allowed by ISO C. */
typedef int board_debug_release_placeholder_t;

#endif /* DEBUG */

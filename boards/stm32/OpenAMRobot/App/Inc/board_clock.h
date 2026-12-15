/* SPDX-License-Identifier: MIT */
#ifndef BOARD_CLOCK_H
#define BOARD_CLOCK_H

#include "oamr/tick_clock.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Boot-relative 64-bit monotonic microseconds from TIM13 (16 bits, 2 MHz) with
 * the 1 ms HAL tick as the wrap reference. Usable from the main loop and from
 * interrupts (the update runs with interrupts masked). Never returns 0 or a
 * smaller value than before. On a discontinuity (counter reset, reference step
 * backwards or disagreement) the status is not OAMR_TICK_OK and
 * board_clock_epoch() has changed: any time-derived state stored with an
 * older epoch is stale and must be treated as reset.
 */
void board_clock_init(void);
oamr_tick_status_t board_clock_now_us(uint64_t *now_us);
uint32_t board_clock_epoch(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CLOCK_H */

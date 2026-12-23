/* SPDX-License-Identifier: MIT */
#ifndef BOARD_CLOCK_H
#define BOARD_CLOCK_H

#include "oamr/tick_clock.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Boot-relative 64-bit monotonic microseconds from TIM13 (16 bits, 1 MHz) with
 * the 1 ms HAL tick as the wrap reference. Usable from the main loop and from
 * interrupts (the update runs with interrupts masked). Never returns 0 or a
 * smaller value than before. On a discontinuity (counter reset, reference step
 * backwards or disagreement) the status is not OAMR_TICK_OK and
 * board_clock_epoch() has changed: any time-derived state stored with an
 * older epoch is stale and must be treated as reset.
 *
 * If the cumulative check (tick_clock.h) fails, for example because TIM13 has
 * stopped while the HAL tick runs, the status is OAMR_TICK_FAILED from then on
 * and board_clock_failed() is true until the next reset. Only
 * oamr_tick_status_ok() statuses may be used to take a decision or refresh the
 * watchdog; the time returned after a failure follows the HAL tick alone.
 */
void board_clock_init(void);
oamr_tick_status_t board_clock_now_us(uint64_t *now_us);
uint32_t board_clock_epoch(void);
bool board_clock_failed(void);

/*
 * The one test for "this time may be used to decide something": the status that
 * board_clock_now_us() returned is OK or STARTED AND the fine counter has been proven to
 * be running recently (oamr_tick_clock_usable). The clock starts UNPROVEN: STARTED and every pass
 * before the first completed window of 20 ms of proven time are not usable (independent firmware
 * audit, 19 Dec round-4 spot-check). Time is reconstructed from the HAL tick, so
 * a status of OK alone does not show that TIM13 runs: a counter that is stopped, or sampled
 * only every 65 ms (a whole wrap), looks consistent. Anything that acts on time, in the loop
 * or in an interrupt, uses this and not oamr_tick_status_ok() alone. The counter must be
 * sampled at least every 30 ms (half its 65.5 ms range less the tolerance) for the proof to
 * accumulate, and a proof refreshes every 20 ms of such sampling and goes stale after 80 ms.
 */
bool board_clock_usable(oamr_tick_status_t status);

/*
 * True once for each checked advance of the HAL tick since the last call, and only while the clock is proven
 * (oamr_tick_clock_take_progress). The watchdog is refreshed only when this returns true, as the last test of
 * a pass: a loop in which neither TIM13 nor the HAL tick moves (both frozen, so that an old proof never ages)
 * therefore stops refreshing at once, however many passes it makes. Main loop only.
 */
bool board_clock_take_progress(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_CLOCK_H */

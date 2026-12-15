/* SPDX-License-Identifier: MIT */
#ifndef OAMR_TICK_CLOCK_H
#define OAMR_TICK_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Wrap-safe 64-bit monotonic microsecond clock built from a free-running
 * hardware counter. Portable: it never reads a counter, a tick function or an
 * interrupt mask itself. The board samples its counters (inside whatever
 * critical section it needs) and passes the raw values in.
 *
 * Two sources are used so that a missed wrap cannot go unnoticed:
 *   fine      a free-running counter of 8..32 bits at fine_hz (for example a
 *             16-bit timer). It gives the resolution but wraps quickly.
 *   reference a 32-bit millisecond tick (for example the HAL tick). It gives
 *             the coarse elapsed time and resolves how many times the fine
 *             counter wrapped, so a caller may stall for up to 2^31 ms.
 *
 * Elapsed fine ticks are accepted only if they agree with the reference to
 * within a tolerance. Otherwise the clock still never decreases, but it
 * reports a discontinuity and increments its epoch. A caller that stored an
 * epoch with a timestamp must treat a different epoch as "time was reset":
 * the stored timestamp is stale.
 *
 * Without a reference (update_unreferenced) the caller must sample at least
 * once per half range of the fine counter. A step of half a range or more is
 * reported as ambiguous: it is either a missed wrap or a counter that moved
 * backwards, and the clock cannot tell which.
 */

typedef enum {
    OAMR_TICK_INVALID_ARG = 0,  /* zero is not silently healthy */
    OAMR_TICK_OK = 1,
    OAMR_TICK_STARTED = 2,      /* first sample after init: epoch becomes 1 */
    OAMR_TICK_RESYNCED = 3,     /* fine counter and reference disagree */
    OAMR_TICK_BACKWARDS = 4,    /* reference moved backwards */
    OAMR_TICK_AMBIGUOUS = 5     /* unreferenced step >= half range */
} oamr_tick_status_t;

typedef struct {
    uint32_t fine_mask;
    uint32_t fine_hz;
    uint32_t ticks_per_ms;
    uint32_t tolerance_ticks;
    uint32_t last_fine;
    uint32_t last_ref_ms;
    uint64_t ticks;
    uint64_t last_us;
    uint32_t epoch;
    uint32_t discontinuities;
    bool started;
} oamr_tick_clock_t;

/*
 * fine_bits 8..32. fine_hz must be a non-zero multiple of 1000. A reference
 * tolerance of at least 1 ms is required (the reference is read with 1 ms
 * granularity) and twice the tolerance must be shorter than one fine range.
 * Returns false and leaves the clock unusable (every update reports
 * OAMR_TICK_INVALID_ARG) if the parameters are not acceptable.
 */
bool oamr_tick_clock_init(oamr_tick_clock_t *clock, uint8_t fine_bits,
                          uint32_t fine_hz, uint32_t reference_tolerance_ms);

/*
 * Samples both counters. On success *now_us is the boot-relative time in
 * microseconds. It is never 0 and never smaller than a value returned
 * earlier, including after a discontinuity. Returns OAMR_TICK_STARTED for the
 * first sample, OAMR_TICK_OK for a consistent step, and a discontinuity
 * status (RESYNCED, BACKWARDS) after which oamr_tick_clock_epoch() has
 * changed. RESYNCED advances the clock by the reference's elapsed time.
 * BACKWARDS does not advance it.
 */
oamr_tick_status_t oamr_tick_clock_update(oamr_tick_clock_t *clock,
                                          uint32_t fine, uint32_t reference_ms,
                                          uint64_t *now_us);

/* Single-source variant; see the note above about the half-range rule. */
oamr_tick_status_t oamr_tick_clock_update_unreferenced(oamr_tick_clock_t *clock,
                                                       uint32_t fine,
                                                       uint64_t *now_us);

/* Increments on every discontinuity; 0 before the first sample. */
uint32_t oamr_tick_clock_epoch(const oamr_tick_clock_t *clock);

/* floor(ticks * 1e6 / hz) without 64-bit overflow. hz must be non-zero. */
uint64_t oamr_tick_clock_ticks_to_us(uint64_t ticks, uint32_t hz);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_TICK_CLOCK_H */

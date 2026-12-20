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
 * Time and proof are separate (independent firmware audit, 19 Dec spot-check). Time is
 * reconstructed from the reference: a step in which the fine counter wrapped whole times
 * is still added to the clock (the reference says how many wraps), and its status is OK.
 * But that step PROVES nothing about the counter: a counter that is stopped, or that moved
 * by an exact multiple of its range, looks the same as one that was reconstructed. Only a
 * step in which the raw modular delta is itself within the tolerance of the elapsed
 * reference time (no whole wrap inferred, so the step is shorter than about half a range)
 * is evidence that the counter is running. Those steps feed a window:
 *
 *   - every proven step is added to the window (reference ms, raw fine ticks) and the
 *     running difference, fine ticks minus reference time times fine_hz, is checked at
 *     once: it must stay within one tolerance. The errors of single steps cancel, so the
 *     tolerance does not grow with the window, and a stopped counter leaves it within
 *     about 3 ms of reference time whatever the phase of the window (a counter at a
 *     fraction of its rate within a few more);
 *   - a step that inferred a wrap, or that reported RESYNCED or BACKWARDS, breaks the
 *     continuity and starts the window again;
 *   - when a window has collected window_ms (10 tolerances) of proven time without leaving
 *     the tolerance, the proof is refreshed.
 *
 * The clock starts UNPROVEN (independent firmware audit, 19 Dec round-4 spot-check): a counter that has
 * been read once proves nothing, so the first sample, STARTED, and every step before the first completed
 * window are not usable. The proof is earned by a window and by nothing else.
 *
 * oamr_tick_clock_proven() is true while a window has been completed, the last completion is not older than
 * proof_max_age_ms (4 windows by default, 80 ms for the board), nothing has failed, and the inputs have not
 * both stood still: more than max_unchanged_passes (8) consecutive updates in which neither the fine counter
 * nor the reference moved. Age is measured in reference time, so a reference that does not advance would
 * keep any proof fresh for ever; the unchanged-pass rule is what ends it. The rule assumes that 8 passes
 * of the loop do not fit in one tick of the fine counter (1 us): a pass includes the 64-bit divisions of the
 * time conversion, some hundred cycles each at 550 MHz, so a pass takes at least 0.3 us by that estimate
 * alone. That is an estimate, not a measurement (bench item 22 measures the shortest pass); a loop that
 * really were that fast would lose its time validity for a few passes at a time, which is the safe side. A caller that uses time to decide something safety-relevant must require both
 * oamr_tick_status_ok(status) and proven (use oamr_tick_clock_usable()).
 *
 * Recurring service is tied to NEW, MEASURED progress of the fine counter: oamr_tick_clock_take_progress()
 * returns true once for each step in which the reference advanced, the fine counter ticked and the two agreed
 * within the tolerance with no whole wrap inferred, and only while the clock is proven. A step that infers a
 * wrap, disagrees (RESYNCED, BACKWARDS) or in which the fine counter did not tick advances the time at most and
 * never counts (independent firmware audit, 20 Dec round-5 closing check). A watchdog that is serviced only when it returns true is not kept alive by an old proof when
 * both inputs stand still, however many passes the loop makes.
 *
 * What a step proves. A running counter is proven for any gap up to the range less the tolerance
 * (its raw delta is then within the tolerance of the elapsed time). A stopped counter is proven
 * (and fails the running check) only for a gap within the tolerance; for a longer gap its delta
 * of zero is explained only by whole wraps, which is not proof. A counter sampled so rarely that
 * a whole wrap passes between samples (65 ms is just under the range of a 16-bit counter at 1 MHz)
 * therefore cannot be told from a stopped one, and a clock that is never proven is never usable.
 * The sampling cadence the proof requires is a step shorter than the range less the tolerance and
 * a completed window at least every proof_max_age_ms.
 *
 * Failing the running check latches OAMR_TICK_FAILED: every later update reports it, whatever
 * the counters do, until the clock is initialised again; the epoch changes once, when it is
 * latched. A clock initialised with oamr_tick_clock_init_service() also latches the first
 * unexpected jump: a RESYNCED step (fine counter and reference disagree by more than the
 * tolerance) or a BACKWARDS step. There is no deliberate re-baseline in service. This does
 * not promise to detect every re-initialisation of the counter: one that lands on a value
 * consistent with the elapsed time is indistinguishable from a running counter.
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
    OAMR_TICK_AMBIGUOUS = 5,    /* unreferenced step >= half range */
    OAMR_TICK_FAILED = 6        /* cumulative check failed: latched until init */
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
    uint32_t window_ms;         /* health window, reference milliseconds */
    uint64_t window_ref_ms;     /* reference time added to the open window */
    uint64_t window_fine_ticks; /* fine ticks added to the open window */
    uint32_t proof_ref_ms;      /* reference time of the last completed proof window */
    uint32_t proof_max_age_ms;  /* the proof is stale after this long */
    bool proof_valid;           /* a window has been completed since the start or the last break in continuity */
    bool progress_pending;      /* the reference advanced in a checked step that nobody has taken yet */
    uint32_t unchanged_passes;  /* consecutive updates in which neither input moved */
    uint32_t max_unchanged_passes;
    bool latch_jumps;           /* service mode: RESYNCED and BACKWARDS latch the failure */
    bool failed;                /* latched: the cumulative check failed */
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

/*
 * As oamr_tick_clock_init(), for use in service: a RESYNCED or BACKWARDS step latches
 * OAMR_TICK_FAILED (see above). The plain init keeps the earlier behaviour (such a step is
 * reported and the clock goes on), which the unit tests of the portable module rely on.
 */
bool oamr_tick_clock_init_service(oamr_tick_clock_t *clock, uint8_t fine_bits,
                                  uint32_t fine_hz, uint32_t reference_tolerance_ms);

/* Single-source variant; see the note above about the half-range rule. */
oamr_tick_status_t oamr_tick_clock_update_unreferenced(oamr_tick_clock_t *clock,
                                                       uint32_t fine,
                                                       uint64_t *now_us);

/*
 * The only statuses that may feed a decision are OK and STARTED. Every other
 * status, including one never seen before, is a failure.
 */
static inline bool oamr_tick_status_ok(oamr_tick_status_t status)
{
    return status == OAMR_TICK_OK || status == OAMR_TICK_STARTED;
}

/* True once the cumulative check has failed (until the next init). */
bool oamr_tick_clock_failed(const oamr_tick_clock_t *clock);

/*
 * True while the proof that the fine counter is running is fresh (see above): a window has been
 * completed, nothing has failed, the last completed proof window is at most proof_max_age_ms of
 * reference time old, and the inputs have not both stood still for more than max_unchanged_passes.
 */
bool oamr_tick_clock_proven(const oamr_tick_clock_t *clock);

/*
 * True once for each MEASURED advance of the fine counter since the last call (see above), and only while the clock is proven.
 * For the recurring service of an independent watchdog: it is false in a loop that runs without the
 * reference moving, however fresh the proof looks, and false for an unproven or failed clock.
 */
bool oamr_tick_clock_take_progress(oamr_tick_clock_t *clock);

/*
 * The one test for "time may be used to decide something": the status of the update is OK
 * or STARTED and the proof is fresh (which implies that a window has been completed).
 */
bool oamr_tick_clock_usable(const oamr_tick_clock_t *clock, oamr_tick_status_t status);

/* Increments on every discontinuity; 0 before the first sample. */
uint32_t oamr_tick_clock_epoch(const oamr_tick_clock_t *clock);

/* floor(ticks * 1e6 / hz) without 64-bit overflow. hz must be non-zero. */
uint64_t oamr_tick_clock_ticks_to_us(uint64_t ticks, uint32_t hz);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_TICK_CLOCK_H */

/* SPDX-License-Identifier: MIT */
#include "oamr/tick_clock.h"

#include <stddef.h>

#define OAMR_TICK_US_PER_S UINT64_C(1000000)
#define OAMR_TICK_WINDOW_FACTOR 10u
#define OAMR_TICK_PROOF_AGE_WINDOWS 4u
#define OAMR_TICK_MAX_UNCHANGED_PASSES 8u

uint64_t oamr_tick_clock_ticks_to_us(uint64_t ticks, uint32_t hz)
{
    uint64_t whole;
    uint64_t rest;

    if (hz == 0u) {
        return 0u;
    }
    whole = ticks / hz;
    rest = ticks % hz;
    return (whole * OAMR_TICK_US_PER_S) + ((rest * OAMR_TICK_US_PER_S) / hz);
}

bool oamr_tick_clock_init(oamr_tick_clock_t *clock, uint8_t fine_bits,
                          uint32_t fine_hz, uint32_t reference_tolerance_ms)
{
    uint64_t range;
    uint64_t tolerance;

    if (clock == NULL) {
        return false;
    }
    clock->fine_mask = 0u;
    clock->fine_hz = 0u;
    clock->ticks_per_ms = 0u;
    clock->tolerance_ticks = 0u;
    clock->last_fine = 0u;
    clock->last_ref_ms = 0u;
    clock->ticks = 0u;
    clock->last_us = 0u;
    clock->epoch = 0u;
    clock->discontinuities = 0u;
    clock->window_ms = 0u;
    clock->window_ref_ms = 0u;
    clock->window_fine_ticks = 0u;
    clock->proof_ref_ms = 0u;
    clock->proof_max_age_ms = 0u;
    clock->proof_valid = false;
    clock->progress_pending = false;
    clock->unchanged_passes = 0u;
    clock->max_unchanged_passes = 0u;
    clock->latch_jumps = false;
    clock->failed = false;
    clock->started = false;

    if (fine_bits < 8u || fine_bits > 32u || fine_hz == 0u ||
        (fine_hz % 1000u) != 0u || reference_tolerance_ms == 0u) {
        return false;
    }
    range = UINT64_C(1) << fine_bits;
    tolerance = (uint64_t)reference_tolerance_ms * (fine_hz / 1000u);
    if (tolerance * 2u >= range || tolerance > UINT32_MAX) {
        return false;
    }
    clock->fine_mask = (uint32_t)(range - 1u);
    clock->fine_hz = fine_hz;
    clock->ticks_per_ms = fine_hz / 1000u;
    clock->tolerance_ticks = (uint32_t)tolerance;
    clock->window_ms = reference_tolerance_ms * OAMR_TICK_WINDOW_FACTOR;
    clock->proof_max_age_ms = clock->window_ms * OAMR_TICK_PROOF_AGE_WINDOWS;
    clock->max_unchanged_passes = OAMR_TICK_MAX_UNCHANGED_PASSES;
    return true;
}

bool oamr_tick_clock_init_service(oamr_tick_clock_t *clock, uint8_t fine_bits,
                                  uint32_t fine_hz, uint32_t reference_tolerance_ms)
{
    if (!oamr_tick_clock_init(clock, fine_bits, fine_hz, reference_tolerance_ms)) {
        return false;
    }
    clock->latch_jumps = true;
    return true;
}

static bool oamr_tick_usable(const oamr_tick_clock_t *clock)
{
    return clock != NULL && clock->fine_hz != 0u;
}

static uint64_t oamr_tick_publish(oamr_tick_clock_t *clock)
{
    uint64_t us = oamr_tick_clock_ticks_to_us(clock->ticks, clock->fine_hz);

    if (us < clock->last_us) {
        us = clock->last_us;
    }
    if (us == 0u) {
        us = 1u;
    }
    clock->last_us = us;
    return us;
}

static void oamr_tick_discontinuity(oamr_tick_clock_t *clock)
{
    clock->epoch += 1u;
    clock->discontinuities += 1u;
    /* Whatever was proven before says nothing about the counter after a break in continuity. */
    clock->proof_valid = false;
    clock->progress_pending = false;
}

static void oamr_tick_window_restart(oamr_tick_clock_t *clock)
{
    clock->window_ref_ms = 0u;
    clock->window_fine_ticks = 0u;
}

/*
 * Adds one proven step (raw fine ticks, no wrap inferred) to the window and returns true if
 * the running difference left the tolerance. The window is complete, and the proof refreshed,
 * when it has collected window_ms of reference time.
 */
static bool oamr_tick_window_add(oamr_tick_clock_t *clock, uint32_t delta_ref,
                                 uint64_t fine_ticks, uint32_t reference_ms)
{
    uint64_t expected;

    clock->window_ref_ms += delta_ref;
    clock->window_fine_ticks += fine_ticks;
    expected = clock->window_ref_ms * clock->ticks_per_ms;
    if (clock->window_fine_ticks + clock->tolerance_ticks < expected ||
        clock->window_fine_ticks > expected + clock->tolerance_ticks) {
        return true;
    }
    if (clock->window_ref_ms >= clock->window_ms) {
        clock->proof_ref_ms = reference_ms;
        clock->proof_valid = true;
        oamr_tick_window_restart(clock);
    }
    return false;
}

static oamr_tick_status_t oamr_tick_start(oamr_tick_clock_t *clock,
                                          uint32_t fine, uint32_t reference_ms,
                                          uint64_t *now_us)
{
    clock->last_fine = fine & clock->fine_mask;
    clock->last_ref_ms = reference_ms;
    clock->ticks = 0u;
    oamr_tick_window_restart(clock);
    /* Started UNPROVEN: a sample taken once proves nothing about a counter that has been read only once. The
     * proof is a completed window of proven steps. */
    clock->proof_ref_ms = reference_ms;
    clock->proof_valid = false;
    clock->progress_pending = false;
    clock->unchanged_passes = 0u;
    clock->started = true;
    clock->epoch += 1u;
    *now_us = oamr_tick_publish(clock);
    return OAMR_TICK_STARTED;
}

oamr_tick_status_t oamr_tick_clock_update(oamr_tick_clock_t *clock,
                                          uint32_t fine, uint32_t reference_ms,
                                          uint64_t *now_us)
{
    uint32_t delta_fine;
    uint32_t delta_ref;
    uint64_t expected;
    uint64_t low;
    uint64_t high;
    uint64_t range;
    uint64_t wraps = 0u;
    uint64_t candidate;

    if (!oamr_tick_usable(clock) || now_us == NULL) {
        return OAMR_TICK_INVALID_ARG;
    }
    fine &= clock->fine_mask;
    if (!clock->started) {
        return oamr_tick_start(clock, fine, reference_ms, now_us);
    }

    delta_ref = reference_ms - clock->last_ref_ms;
    if (delta_ref >= UINT32_C(0x80000000)) {
        const bool was_failed = clock->failed;

        clock->last_fine = fine;
        clock->last_ref_ms = reference_ms;
        oamr_tick_window_restart(clock);
        if (!was_failed) {
            oamr_tick_discontinuity(clock);
            if (clock->latch_jumps) {
                clock->failed = true;
            }
        }
        *now_us = oamr_tick_publish(clock);
        return was_failed ? OAMR_TICK_FAILED : OAMR_TICK_BACKWARDS;
    }
    if (clock->failed) {
        /* Latched. Time keeps following the reference, the only clock left. */
        clock->last_fine = fine;
        clock->last_ref_ms = reference_ms;
        clock->ticks += (uint64_t)delta_ref * clock->ticks_per_ms;
        *now_us = oamr_tick_publish(clock);
        return OAMR_TICK_FAILED;
    }

    delta_fine = (fine - clock->last_fine) & clock->fine_mask;
    range = (uint64_t)clock->fine_mask + 1u;
    if (delta_ref == 0u && delta_fine == 0u) {
        /* Neither input moved since the last update: not evidence of anything. */
        if (clock->unchanged_passes < UINT32_MAX) {
            clock->unchanged_passes += 1u;
        }
    } else {
        clock->unchanged_passes = 0u;
    }
    expected = (uint64_t)delta_ref * clock->ticks_per_ms;
    low = expected > clock->tolerance_ticks ? expected - clock->tolerance_ticks : 0u;
    high = expected + clock->tolerance_ticks;
    if (low > delta_fine) {
        wraps = (low - delta_fine + range - 1u) / range;
    }
    candidate = delta_fine + (wraps * range);

    clock->last_fine = fine;
    clock->last_ref_ms = reference_ms;
    if (candidate > high) {
        /* The counter and the reference disagree by more than the tolerance. */
        oamr_tick_window_restart(clock);
        clock->ticks += expected;
        oamr_tick_discontinuity(clock);
        if (clock->latch_jumps) {
            clock->failed = true;
        }
        *now_us = oamr_tick_publish(clock);
        return OAMR_TICK_RESYNCED;
    }
    if (wraps != 0u) {
        /* Time follows the reference, but the step proves and measures nothing about the counter: no progress. */
        oamr_tick_window_restart(clock);
        clock->ticks += candidate;
        *now_us = oamr_tick_publish(clock);
        return OAMR_TICK_OK;
    }
    if (oamr_tick_window_add(clock, delta_ref, delta_fine, reference_ms)) {
        clock->failed = true;
        clock->ticks += expected;
        oamr_tick_discontinuity(clock);
        *now_us = oamr_tick_publish(clock);
        return OAMR_TICK_FAILED;
    }
    clock->ticks += candidate;
    /* MEASURED progress of the fine counter: no wrap was inferred, the step is within the tolerance of the reference, and
     * both inputs moved. A step that infers (a whole wrap), that disagrees (RESYNCED) or in which TIM13 did not tick
     * advances the time at most, and never serves the watchdog (independent firmware audit, 20 Dec round-5 closing check). */
    if (delta_ref != 0u && delta_fine != 0u) {
        clock->progress_pending = true;
    }
    *now_us = oamr_tick_publish(clock);
    return OAMR_TICK_OK;
}

oamr_tick_status_t oamr_tick_clock_update_unreferenced(oamr_tick_clock_t *clock,
                                                       uint32_t fine,
                                                       uint64_t *now_us)
{
    uint32_t delta_fine;
    uint64_t range;

    if (!oamr_tick_usable(clock) || now_us == NULL) {
        return OAMR_TICK_INVALID_ARG;
    }
    fine &= clock->fine_mask;
    if (!clock->started) {
        return oamr_tick_start(clock, fine, 0u, now_us);
    }
    delta_fine = (fine - clock->last_fine) & clock->fine_mask;
    range = (uint64_t)clock->fine_mask + 1u;
    clock->last_fine = fine;
    if ((uint64_t)delta_fine >= (range / 2u)) {
        oamr_tick_discontinuity(clock);
        *now_us = oamr_tick_publish(clock);
        return OAMR_TICK_AMBIGUOUS;
    }
    clock->ticks += delta_fine;
    *now_us = oamr_tick_publish(clock);
    return OAMR_TICK_OK;
}

bool oamr_tick_clock_failed(const oamr_tick_clock_t *clock)
{
    return clock != NULL && clock->failed;
}

bool oamr_tick_clock_proven(const oamr_tick_clock_t *clock)
{
    if (clock == NULL || !clock->started || clock->failed || !clock->proof_valid) {
        return false;
    }
    if (clock->unchanged_passes > clock->max_unchanged_passes) {
        return false;
    }
    return (uint32_t)(clock->last_ref_ms - clock->proof_ref_ms) <= clock->proof_max_age_ms;
}

bool oamr_tick_clock_take_progress(oamr_tick_clock_t *clock)
{
    if (!oamr_tick_clock_proven(clock) || !clock->progress_pending) {
        return false;
    }
    clock->progress_pending = false;
    return true;
}

bool oamr_tick_clock_usable(const oamr_tick_clock_t *clock, oamr_tick_status_t status)
{
    return oamr_tick_status_ok(status) && oamr_tick_clock_proven(clock);
}

uint32_t oamr_tick_clock_epoch(const oamr_tick_clock_t *clock)
{
    return clock != NULL ? clock->epoch : 0u;
}

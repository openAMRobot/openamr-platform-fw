/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "board_base_status.h"
#include "board_bms.h"
#include "board_clock.h"
#include "board_drive.h"
#include "board_io.h"
#include "board_lift.h"
#include "board_loop.h"
#include "board_sense.h"
#include "board_transport.h"
#include "board_uros.h"
#include "board_watchdog.h"
#include "oamr_board_config.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * The real board_loop.c (the watchdog gate) with host stand-ins for the hardware it calls. The clock
 * is the real portable oamr_tick_clock, initialised as the board does (oamr_tick_clock_init_service)
 * and fed from two simulated counters in exactly the way board_clock.c feeds it from TIM13 and the
 * HAL tick. The stand-ins count what the loop does: watchdog refreshes, debouncer resets and
 * invalidations of the A/M reading.
 */

#define FINE_MASK UINT32_C(0xFFFF)

static oamr_tick_clock_t sim_clock;
static uint32_t sim_fine;
static uint32_t sim_ref;
static unsigned int refreshes;
static uint32_t ref_at_last_refresh;
static unsigned int io_resets;
static unsigned int sense_invalidations;
static bool sense_valid;
static uint64_t sense_time_us;
static oamr_tick_status_t last_status;

oamr_tick_status_t board_clock_now_us(uint64_t *now_us)
{
    last_status = oamr_tick_clock_update(&sim_clock, sim_fine & FINE_MASK, sim_ref, now_us);
    return last_status;
}

uint32_t board_clock_epoch(void)
{
    return oamr_tick_clock_epoch(&sim_clock);
}

bool board_clock_failed(void)
{
    return oamr_tick_clock_failed(&sim_clock);
}

bool board_clock_usable(oamr_tick_status_t status)
{
    return oamr_tick_clock_usable(&sim_clock, status);
}

bool board_clock_take_progress(void)
{
    return oamr_tick_clock_take_progress(&sim_clock);
}

void board_clock_init(void)
{
    uint64_t first = 0u;

    (void)oamr_tick_clock_init_service(&sim_clock, OAMR_TIM13_COUNTER_BITS, OAMR_TIM13_TICK_HZ,
                                       OAMR_CLOCK_REFERENCE_TOLERANCE_MS);
    (void)board_clock_now_us(&first);
}

void board_io_init(void)
{
}

void board_io_reset(void)
{
    io_resets++;
}

bool board_io_poll(uint64_t now_us)
{
    (void)now_us;
    return true;
}

bool board_sense_sample(uint64_t now_us)
{
    sense_valid = true;
    sense_time_us = now_us;
    return true;
}

bool board_sense_fresh(uint64_t now_us)
{
    return sense_valid && now_us >= sense_time_us &&
           (now_us - sense_time_us) <= ((uint64_t)OAMR_SENSE_MAX_AGE_MS * UINT64_C(1000));
}

void board_sense_invalidate(void)
{
    sense_valid = false;
    sense_invalidations++;
}

/* The modules of the drive path, the BMS, the status and the micro-ROS client: the loop calls them only on a trusted clock (independent firmware audit, finding H1 and the 19 Dec
 * spot-check: a stopped TIM13 withholds the refresh in THIS loop, and nothing that acts on time or publishes something derived from it runs on a time that cannot be trusted). */
static unsigned int drive_polls;
static unsigned int bms_polls;
static unsigned int status_polls;
static unsigned int uros_polls;
static unsigned int uros_lost;

void board_transport_init(void)
{
}

void board_drive_init(void)
{
}

void board_drive_poll(uint64_t now_us)
{
    (void)now_us;
    drive_polls++;
}

void board_base_status_init(uint64_t now_us)
{
    (void)now_us;
}

void board_base_status_poll(uint64_t now_us)
{
    (void)now_us;
    status_polls++;
}

void board_bms_init(void)
{
}

void board_bms_poll(uint64_t now_us)
{
    (void)now_us;
    bms_polls++;
}

/* The lift permit of lane H (board_lift.c) is not under test here: counted, so that a pass is seen to call it, a clock discontinuity to reset it, and a failed clock NOT to call
 * it (nothing of the lift link is retried or sent on a time that cannot be trusted). */
static unsigned int lift_polls;
static unsigned int lift_resets;

void board_lift_init(void)
{
}

void board_lift_clock_reset(uint64_t now_us)
{
    (void)now_us;
    lift_resets++;
}

void board_lift_poll(uint64_t now_us, bool health_ok)
{
    (void)now_us;
    (void)health_ok;
    lift_polls++;
}

void board_uros_init(void)
{
}

void board_uros_poll(void)
{
    uros_polls++;
}

void board_uros_clock_lost(void)
{
    uros_lost++;
}

bool board_watchdog_refresh(void)
{
    refreshes++;
    ref_at_last_refresh = sim_ref;
    return true;
}

static void sim_start(void)
{
    sim_fine = 12345u;
    sim_ref = 1000u;
    refreshes = 0u;
    ref_at_last_refresh = 0u;
    io_resets = 0u;
    sense_invalidations = 0u;
    drive_polls = 0u;
    bms_polls = 0u;
    status_polls = 0u;
    lift_polls = 0u;
    lift_resets = 0u;
    uros_polls = 0u;
    uros_lost = 0u;
    sense_valid = false;
    board_clock_init();
    board_loop_init();
}

/* One pass of the main loop after the counters advanced. */
static void pass(uint32_t d_ref_ms, uint32_t d_fine_ticks)
{
    sim_ref += d_ref_ms;
    sim_fine += d_fine_ticks;
    board_loop_pass();
}

static uint32_t rng_state = 2463534242u;

static uint32_t rng_next(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

/* A healthy pass of the given length: the counter runs at 1 MHz. */
static void healthy(uint32_t ms)
{
    pass(ms, ms * 1000u);
}

static void test_healthy_loop_refreshes_every_pass(void)
{
    unsigned int i;

    sim_start();
    /* 1 ms passes, the 16-bit counter wrapping about every 65 of them. */
    for (i = 0u; i < 100000u; i++) {
        healthy(1u);
    }
    /* The clock starts unproven: the first 19 passes are invalid (nothing refreshed, the inputs and the A/M
     * reading dropped), the 20th completes the first proof window and every pass after it refreshes. */
    CHECK(refreshes == 100000u - 19u);
    CHECK(!board_clock_failed());
    CHECK(sense_invalidations == 19u);
    CHECK(io_resets == 19u);
    CHECK(board_loop_time_valid());
    /* A healthy pass runs every poll; the first 19 passes were invalid (the clock starts unproven) and ran none of them. */
    CHECK(uros_polls == 100000u - 19u);
    CHECK(uros_lost == 19u); /* the invalid passes of the unproven start clear the pending uROS state */
    CHECK(drive_polls == 100000u - 19u);
    CHECK(bms_polls == 100000u - 19u);
    CHECK(status_polls == 100000u - 19u);
    CHECK(lift_polls == 100000u - 19u); /* the lift permit and its link are polled on a valid pass only */
    /* Passes faster than the HAL tick: three of four see the same millisecond and add no progress, so the
     * watchdog is refreshed once per HAL tick (new checked progress), 100,000 times for 400,000 passes. */
    refreshes = 0u;
    for (i = 0u; i < 400000u; i++) {
        pass(((i % 4u) == 3u) ? 1u : 0u, 250u);
    }
    CHECK(refreshes == 100000u);
    CHECK(board_loop_time_valid());
    CHECK(!board_clock_failed());
}

static void test_healthy_loop_with_slow_passes_and_stalls_keeps_refreshing(void)
{
    static const uint32_t period[] = {10u, 20u, 30u, 45u, 63u};
    unsigned int p;
    unsigned int i;

    for (p = 0u; p < sizeof period / sizeof period[0]; p++) {
        sim_start();
        for (i = 0u; i < 3000u; i++) {
            healthy(period[p]);
        }
        /* Valid from the pass in which 20 ms of proven reference time have been added. */
        CHECK(refreshes == 3000u - (period[p] >= 20u ? 0u : ((20u + period[p] - 1u) / period[p]) - 1u));
        CHECK(!board_clock_failed());
    }
    /* 1 ms passes with a healthy stall of 45 ms (the service budget) every 200 passes. */
    sim_start();
    for (i = 0u; i < 4000u; i++) {
        healthy(((i % 200u) == 199u) ? 45u : 1u);
    }
    CHECK(refreshes == 4000u - 19u);
    CHECK(!board_clock_failed());
    CHECK(board_loop_time_valid());
}

/* The step lengths of the freezes below. */
static uint32_t step_one(void)
{
    return 1u;
}

static uint32_t step_zero_or_one(void)
{
    return rng_next() % 2u;
}

static uint32_t step_one_or_two(void)
{
    return 1u + (rng_next() % 2u);
}

static void check_stop_is_caught(uint32_t (*step_ms)(void), unsigned int healthy_ms)
{
    uint32_t freeze_at;
    unsigned int i;
    unsigned int refreshed_later;

    sim_start();
    for (i = 0u; i < 200u + healthy_ms; i++) {
        healthy(1u);
    }
    CHECK(refreshes == 200u + healthy_ms - 19u);
    freeze_at = sim_ref;
    /* TIM13 stops while the HAL tick runs. */
    for (i = 0u; i < 2000u; i++) {
        pass(step_ms(), 0u);
    }
    /* The last refresh comes at most 5 reference ms after the freeze, whatever the phase of the window
     * the freeze fell in, against a run period of 95 ms or more (and not 21 ms, as with a window that is
     * only checked when it is complete). */
    CHECK((ref_at_last_refresh - freeze_at) <= 5u);
    CHECK(board_clock_failed());
    CHECK(last_status == OAMR_TICK_FAILED);
    CHECK(!board_loop_time_valid());
    CHECK(sense_invalidations > 0u);
    CHECK(io_resets > 0u);
    refreshed_later = refreshes;
    {
        const unsigned int dbs_before = drive_polls + bms_polls + status_polls;
        const unsigned int lift_before = lift_polls;
        const unsigned int uros_before = uros_polls;
        const unsigned int lost_before = uros_lost;

        for (i = 0u; i < 100000u; i++) {
            pass(step_ms(), 0u);
        }
        CHECK(refreshes == refreshed_later);
        /* The drive path (the freshness of the host's command, the drive's feedback and the supervisor), the BMS and the status are not run on a time that cannot be trusted ... */
        CHECK(drive_polls + bms_polls + status_polls == dbs_before);
        /* ... nor is the lift permit and the CTL-017 link: its retries, its heartbeat and its permit frames (CTL-017's own 200 ms stale rule withdraws the permit on the silence). */
        CHECK(lift_polls == lift_before);
        /* ... and neither is the micro-ROS client: its poll is not called (a stale status or permit message is not retried or published), it is told that the clock is gone, every pass. The
         * count of its calls was never checked for absence. */
        CHECK(uros_polls == uros_before);
        CHECK(uros_lost - lost_before == 100000u);
    }
}

static void test_stopped_timer_one_ms_per_pass_at_every_phase(void)
{
    unsigned int h;

    for (h = 0u; h < 45u; h++) {
        check_stop_is_caught(step_one, h);
    }
}

static void test_stopped_timer_zero_or_one_ms_per_pass_at_every_phase(void)
{
    unsigned int h;

    for (h = 0u; h < 45u; h++) {
        check_stop_is_caught(step_zero_or_one, h);
    }
}

static void test_stopped_timer_one_or_two_ms_per_pass_at_every_phase(void)
{
    unsigned int h;

    for (h = 0u; h < 45u; h++) {
        check_stop_is_caught(step_one_or_two, h);
    }
}

static void test_a_counter_that_never_moves_with_a_slow_loop_stops_the_refresh(void)
{
    static const uint32_t period[] = {3u, 5u, 20u, 30u, 31u, 45u, 63u, 64u, 65u, 66u, 100u};
    unsigned int p;
    unsigned int i;

    for (p = 0u; p < sizeof period / sizeof period[0]; p++) {
        sim_start();
        for (i = 0u; i < 10000u; i++) {
            pass(period[p], 0u);
        }
        /* At most the passes while the proof given at start-up is fresh (80 ms), and then none, however long
         * the loop runs: 10,000 of 10,000 refreshes before. */
        CHECK(refreshes <= 80u / period[p] + 1u);
        CHECK(!board_loop_time_valid());
    }
}

static void test_the_65_ms_constant_count_of_the_audit(void)
{
    unsigned int i;

    sim_start();
    for (i = 0u; i < 10000u; i++) {
        pass(65u, 0u);
        CHECK(last_status == OAMR_TICK_OK || i == 0u);
    }
    /* The reconstructed time looks right (every status OK), the counter is not proven. */
    CHECK(refreshes <= 1u);
    CHECK(!board_clock_failed());
    CHECK(!board_loop_time_valid());
    /* A running counter sampled every 65 ms is proven: the same loop refreshes. */
    sim_start();
    for (i = 0u; i < 10000u; i++) {
        pass(65u, 65000u);
    }
    CHECK(refreshes == 10000u);
}

static void test_the_unusable_clock_stops_the_refresh_until_a_window_completes(void)
{
    unsigned int i;
    unsigned int resumed_after = 0u;

    sim_start();
    for (i = 0u; i < 300u; i++) {
        healthy(1u);
    }
    /* A healthy stall of 500 ms: the clock is right, not proven. The watchdog is gone by then in any case;
     * the point is that the refresh waits for a completed window. */
    healthy(500u);
    refreshes = 0u;
    for (i = 0u; i < 100u && resumed_after == 0u; i++) {
        healthy(1u);
        if (refreshes != 0u) {
            resumed_after = i + 1u;
        }
    }
    CHECK(resumed_after == 20u);
    CHECK(!board_clock_failed());
}

static void test_stopped_timer_with_alternating_disagreeing_steps(void)
{
    uint32_t freeze_at;
    unsigned int i;
    unsigned int refreshed;

    sim_start();
    for (i = 0u; i < 200u; i++) {
        healthy(1u);
    }
    freeze_at = sim_ref;
    for (i = 0u; i < 2000u; i++) {
        pass(((i % 2u) == 0u) ? 5u : 1u, 0u);
    }
    /* The first 5 ms step is a jump: the failure is latched on it. */
    CHECK((ref_at_last_refresh - freeze_at) <= 1u);
    CHECK(board_clock_failed());
    refreshed = refreshes;
    for (i = 0u; i < 1000u; i++) {
        healthy(1u);
    }
    CHECK(refreshes == refreshed);
}

static void test_a_jump_is_latched(void)
{
    unsigned int i;
    unsigned int before;

    sim_start();
    for (i = 0u; i < 200u; i++) {
        healthy(1u);
    }
    before = refreshes;
    /* The counter jumps by 39 ms of ticks in 1 ms (a re-initialised timer, a disturbed counter). */
    pass(1u, 40000u);
    CHECK(last_status == OAMR_TICK_RESYNCED);
    CHECK(board_clock_failed());
    CHECK(refreshes == before);
    CHECK(io_resets > 0u);
    CHECK(sense_invalidations > 0u);
    for (i = 0u; i < 5000u; i++) {
        healthy(1u);
    }
    CHECK(refreshes == before);
    CHECK(!board_loop_time_valid());
}

static void test_a_reference_stall_of_3_ms_is_a_jump_and_is_latched(void)
{
    unsigned int i;
    unsigned int before;

    sim_start();
    for (i = 0u; i < 200u; i++) {
        healthy(1u);
    }
    before = refreshes;
    /* A long interrupt hides the 1 ms HAL tick for 3 ms. In service there is no re-baseline: this resets. */
    pass(0u, 3000u);
    CHECK(last_status == OAMR_TICK_RESYNCED);
    CHECK(board_clock_failed());
    for (i = 0u; i < 1000u; i++) {
        healthy(1u);
    }
    CHECK(refreshes == before);
}

static void test_the_time_guard_for_other_pollers(void)
{
    /* How a poller that is not inside board_loop_pass() (the micro-ROS poll of a later phase) is stopped by a
     * failed clock: it asks board_loop_time_valid() of the pass that has just run. */
    unsigned int polls = 0u;
    unsigned int polls_unguarded = 0u;
    unsigned int i;

    sim_start();
    CHECK(!board_loop_time_valid());
    for (i = 0u; i < 500u; i++) {
        healthy(1u);
        polls_unguarded++;
        if (board_loop_time_valid()) {
            polls++;
        }
    }
    CHECK(polls == 500u - 19u);
    for (i = 0u; i < 500u; i++) {
        pass(1u, 0u);
        polls_unguarded++;
        if (board_loop_time_valid()) {
            polls++;
        }
    }
    CHECK(polls <= 500u - 19u + 3u);
    CHECK(polls_unguarded == 1000u);
    CHECK(!board_loop_time_valid());
}

/* ---- Round 5, finding H1 (independent firmware audit, 19 Dec round-4 spot-check) ---------------
 * The clock started with the proof already granted, and a proof only ever aged in reference time, so
 * an unchanging reference kept it fresh. Each test is one counterexample of the audit. */

static void test_an_unchanged_first_pass_is_invalid_and_does_not_refresh(void)
{
    unsigned int i;

    sim_start();
    board_loop_pass(); /* nothing has moved since the first sample at init */
    CHECK(!board_loop_time_valid());
    CHECK(refreshes == 0u);
    for (i = 0u; i < 8u; i++) {
        board_loop_pass();
    }
    CHECK(!board_loop_time_valid());
    CHECK(refreshes == 0u);
    CHECK(sense_invalidations > 0u);
}

static void test_time_becomes_valid_only_after_a_completed_proof_window(void)
{
    unsigned int i;
    unsigned int first_valid = 0u;

    sim_start();
    for (i = 1u; i <= 60u; i++) {
        healthy(1u);
        if (board_loop_time_valid() && first_valid == 0u) {
            first_valid = i;
        }
        if (first_valid == 0u) {
            CHECK(refreshes == 0u);
        }
    }
    /* 20 ms of proven reference time (window_ms), not the first sample. */
    CHECK(first_valid == 20u);
    CHECK(refreshes >= 40u);
    for (i = 0u; i < 5000u; i++) {
        healthy(1u);
    }
    CHECK(board_loop_time_valid());
    CHECK(!board_clock_failed());
}

static void test_both_inputs_frozen_after_40_ms_stop_time_and_the_refresh(void)
{
    unsigned int i;
    unsigned int before;
    unsigned int became_invalid = 0u;

    sim_start();
    for (i = 0u; i < 40u; i++) {
        healthy(1u);
    }
    CHECK(board_loop_time_valid());
    before = refreshes;
    /* TIM13 and the HAL tick both stand still: nothing moves, the loop keeps running. */
    for (i = 1u; i <= 10000u; i++) {
        pass(0u, 0u);
        if (!board_loop_time_valid() && became_invalid == 0u) {
            became_invalid = i;
        }
    }
    CHECK(refreshes == before);
    CHECK(became_invalid != 0u && became_invalid <= 16u);
    CHECK(!board_loop_time_valid());
    CHECK(sense_invalidations > 0u);
    CHECK(io_resets > 0u);
}

static void test_a_frozen_tim13_65_ms_after_the_first_sample_is_invalid(void)
{
    static const uint32_t gaps[] = {65u, 130u, 1000u};
    unsigned int g;
    unsigned int i;

    for (g = 0u; g < sizeof gaps / sizeof gaps[0]; g++) {
        sim_start();
        pass(gaps[g], 0u);
        CHECK(!board_loop_time_valid());
        CHECK(refreshes == 0u);
        for (i = 0u; i < 100u; i++) {
            pass(1u, 0u);
        }
        CHECK(!board_loop_time_valid());
        CHECK(refreshes == 0u);
    }
}

static void test_the_65_ms_constant_count_never_refreshes_even_once(void)
{
    unsigned int i;

    sim_start();
    for (i = 0u; i < 10000u; i++) {
        pass(65u, 0u);
    }
    CHECK(refreshes == 0u);
    CHECK(!board_loop_time_valid());
}

/* ---- Closing check of round 5, finding B1: an inferred wrap never earns a reload ------------------- */

static void test_an_inferred_wrap_after_a_healthy_proof_gives_no_extra_reload(void)
{
    static const uint32_t gaps[] = {64u, 65u, 66u};
    unsigned int g;
    unsigned int i;

    for (g = 0u; g < sizeof gaps / sizeof gaps[0]; g++) {
        unsigned int before;

        sim_start();
        for (i = 0u; i < 40u; i++) {
            healthy(1u);
        }
        CHECK(board_loop_time_valid());
        before = refreshes;
        /* The audit's probe: the HAL tick advances, TIM13 does not. The time is reconstructed and still valid (the proof
         * is 65 ms old), and nothing is reloaded: TIM13 measured nothing. */
        pass(gaps[g], 0u);
        CHECK(board_loop_time_valid());
        CHECK(refreshes == before);
        /* The next healthy 1 ms step is measured and reloads again. */
        healthy(1u);
        CHECK(refreshes == before + 1u);
    }
}

static void test_a_loop_that_only_infers_wraps_never_reloads(void)
{
    unsigned int i;
    unsigned int before;

    sim_start();
    for (i = 0u; i < 40u; i++) {
        healthy(1u);
    }
    before = refreshes;
    /* 65 ms HAL steps with TIM13 stopped: every step infers a wrap, and the proof expires after 80 ms. */
    for (i = 0u; i < 1000u; i++) {
        pass(65u, 0u);
    }
    CHECK(refreshes == before);
    CHECK(!board_loop_time_valid());
}

int main(void)
{
    RUN(test_healthy_loop_refreshes_every_pass);
    RUN(test_healthy_loop_with_slow_passes_and_stalls_keeps_refreshing);
    RUN(test_stopped_timer_one_ms_per_pass_at_every_phase);
    RUN(test_stopped_timer_zero_or_one_ms_per_pass_at_every_phase);
    RUN(test_stopped_timer_one_or_two_ms_per_pass_at_every_phase);
    RUN(test_a_counter_that_never_moves_with_a_slow_loop_stops_the_refresh);
    RUN(test_the_65_ms_constant_count_of_the_audit);
    RUN(test_the_unusable_clock_stops_the_refresh_until_a_window_completes);
    RUN(test_stopped_timer_with_alternating_disagreeing_steps);
    RUN(test_a_jump_is_latched);
    RUN(test_a_reference_stall_of_3_ms_is_a_jump_and_is_latched);
    RUN(test_the_time_guard_for_other_pollers);
    RUN(test_an_unchanged_first_pass_is_invalid_and_does_not_refresh);
    RUN(test_time_becomes_valid_only_after_a_completed_proof_window);
    RUN(test_both_inputs_frozen_after_40_ms_stop_time_and_the_refresh);
    RUN(test_a_frozen_tim13_65_ms_after_the_first_sample_is_invalid);
    RUN(test_the_65_ms_constant_count_never_refreshes_even_once);
    RUN(test_an_inferred_wrap_after_a_healthy_proof_gives_no_extra_reload);
    RUN(test_a_loop_that_only_infers_wraps_never_reloads);
    return TEST_END();
}

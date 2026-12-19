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
 * The real board_loop.c (the watchdog gate) with host stand-ins for the
 * hardware it calls. The clock is the real portable oamr_tick_clock fed from
 * two simulated counters in exactly the way board_clock.c feeds it from TIM13
 * and the HAL tick. The stand-ins count what the loop does: watchdog refreshes,
 * debouncer resets and invalidations of the A/M reading.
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

void board_clock_init(void)
{
    uint64_t first = 0u;

    (void)oamr_tick_clock_init(&sim_clock, OAMR_TIM13_COUNTER_BITS, OAMR_TIM13_TICK_HZ,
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

/* The modules of the drive path, the BMS, the status and the micro-ROS client: the loop calls them only on a trusted clock (findings H1: a stopped TIM13 withholds the refresh in THIS loop). */
static unsigned int drive_polls;
static unsigned int bms_polls;
static unsigned int status_polls;
static unsigned int uros_polls;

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

/* The lift permit of lane H (board_lift.c) is not under test here: counted, so that a pass is seen to call it and a clock discontinuity to reset it. */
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
    io_resets = 0u;
    drive_polls = 0u;
    bms_polls = 0u;
    status_polls = 0u;
    lift_polls = 0u;
    lift_resets = 0u;
    uros_polls = 0u;
    sense_invalidations = 0u;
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

static void test_healthy_loop_refreshes_every_pass(void)
{
    unsigned int i;

    sim_start();
    /* 1 ms passes, the 16-bit counter wrapping about every 65 of them. */
    for (i = 0u; i < 100000u; i++) {
        pass(1u, 1000u);
    }
    CHECK(refreshes == 100000u);
    CHECK(!board_clock_failed());
    CHECK(sense_invalidations == 0u);
    CHECK(io_resets == 0u);
    /* Passes faster than the HAL tick: three of four see the same millisecond. */
    refreshes = 0u;
    for (i = 0u; i < 400000u; i++) {
        pass(((i % 4u) == 3u) ? 1u : 0u, 250u);
    }
    CHECK(refreshes == 400000u);
    CHECK(!board_clock_failed());
}

static unsigned int refreshes_after_stop(uint32_t (*step_ms)(unsigned int), unsigned int passes)
{
    unsigned int i;
    unsigned int before;

    before = refreshes;
    for (i = 0u; i < passes; i++) {
        pass(step_ms(i), 0u);
    }
    return refreshes - before;
}

static uint32_t step_one(unsigned int i)
{
    (void)i;
    return 1u;
}

static uint32_t step_zero_or_one(unsigned int i)
{
    (void)i;
    return rng_next() % 2u;
}

static uint32_t step_one_or_two(unsigned int i)
{
    (void)i;
    return 1u + (rng_next() % 2u);
}

static uint32_t step_five_then_one(unsigned int i)
{
    return ((i % 2u) == 0u) ? 5u : 1u;
}

static void warm_up(void)
{
    unsigned int i;

    sim_start();
    for (i = 0u; i < 200u; i++) {
        pass(1u, 1000u);
    }
    CHECK(refreshes == 200u);
}

static void check_stop_is_caught(uint32_t (*step_ms)(unsigned int))
{
    unsigned int refreshed_later;
    uint32_t stopped_at;

    warm_up();
    stopped_at = sim_ref;
    /* TIM13 stops while the HAL tick runs. The watchdog is 100 ms: the last refresh may
     * come no later than the 20 ms window after the stop, a fifth of that. */
    (void)refreshes_after_stop(step_ms, 2000u);
    CHECK((ref_at_last_refresh - stopped_at) <= 20u);
    CHECK((ref_at_last_refresh - stopped_at) < OAMR_IWDG_RUN_TIMEOUT_MIN_MS);
    CHECK(board_clock_failed());
    CHECK(last_status == OAMR_TICK_FAILED);
    CHECK(sense_invalidations > 0u);
    CHECK(io_resets > 0u);
    /* Nothing refreshes any more, however long the loop keeps running. */
    refreshed_later = refreshes_after_stop(step_ms, 100000u);
    CHECK(refreshed_later == 0u);
    /* The drive path (and with it the freshness of the host's command, the drive's feedback and the supervisor), the BMS and the status are not run on a time that cannot be trusted. */
    {
        const unsigned int drive_at_failure = drive_polls;
        const unsigned int bms_at_failure = bms_polls;
        const unsigned int status_at_failure = status_polls;
        const unsigned int lift_at_failure = lift_polls;

        CHECK(drive_at_failure > 0u && bms_at_failure > 0u && status_at_failure > 0u && lift_at_failure > 0u);
        (void)refreshes_after_stop(step_ms, 1000u);
        CHECK(drive_polls == drive_at_failure && bms_polls == bms_at_failure && status_polls == status_at_failure && lift_polls == lift_at_failure);
    }
}

static void test_stopped_timer_one_ms_per_pass(void)
{
    check_stop_is_caught(step_one);
}

static void test_stopped_timer_zero_or_one_ms_per_pass(void)
{
    check_stop_is_caught(step_zero_or_one);
}

static void test_stopped_timer_one_or_two_ms_per_pass(void)
{
    check_stop_is_caught(step_one_or_two);
}

static void test_stopped_timer_with_alternating_disagreeing_steps(void)
{
    check_stop_is_caught(step_five_then_one);
}

static void test_failure_is_latched_in_the_loop(void)
{
    unsigned int i;

    warm_up();
    (void)refreshes_after_stop(step_one, 100u);
    CHECK(board_clock_failed());
    refreshes = 0u;
    /* The timer starts again: healthy-looking passes do not bring the authorization back. */
    for (i = 0u; i < 10000u; i++) {
        pass(1u, 1000u);
    }
    CHECK(refreshes == 0u);
    CHECK(board_clock_failed());
}

static void test_reference_starvation_is_not_latched(void)
{
    unsigned int i;
    unsigned int before;

    warm_up();
    /* A long interrupt hides the 1 ms HAL tick for 3 ms and the tick then catches up:
     * two passes disagree (RESYNCED, no refresh, debouncers and A/M reading dropped)
     * and the two steps cancel in the window, so the loop recovers. */
    before = refreshes;
    pass(0u, 3000u);
    CHECK(last_status == OAMR_TICK_RESYNCED);
    pass(4u, 1000u);
    CHECK(last_status == OAMR_TICK_RESYNCED);
    CHECK(refreshes == before);
    CHECK(io_resets > 0u);
    CHECK(sense_invalidations > 0u);
    for (i = 0u; i < 5000u; i++) {
        pass(1u, 1000u);
    }
    CHECK(!board_clock_failed());
    CHECK(refreshes > before + 4900u);
}

static void test_counter_reinitialised_once_is_latched(void)
{
    unsigned int i;
    uint32_t reinit_at;

    warm_up();
    reinit_at = sim_ref;
    /* TIM13 restarts from zero once and runs correctly afterwards. The disagreement
     * is not wiped out by the healthy passes after it: the window it is in fails. */
    pass(1u, 40000u);
    CHECK(last_status == OAMR_TICK_RESYNCED);
    for (i = 0u; i < 100u; i++) {
        pass(1u, 1000u);
    }
    CHECK(board_clock_failed());
    CHECK((ref_at_last_refresh - reinit_at) <= 20u);
    refreshes = 0u;
    for (i = 0u; i < 1000u; i++) {
        pass(1u, 1000u);
    }
    CHECK(refreshes == 0u);
}

int main(void)
{
    RUN(test_healthy_loop_refreshes_every_pass);
    RUN(test_stopped_timer_one_ms_per_pass);
    RUN(test_stopped_timer_zero_or_one_ms_per_pass);
    RUN(test_stopped_timer_one_or_two_ms_per_pass);
    RUN(test_stopped_timer_with_alternating_disagreeing_steps);
    RUN(test_failure_is_latched_in_the_loop);
    RUN(test_reference_starvation_is_not_latched);
    RUN(test_counter_reinitialised_once_is_latched);
    return TEST_END();
}

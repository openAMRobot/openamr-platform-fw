/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/tick_clock.h"

#include <stddef.h>
#include <stdint.h>

__extension__ typedef unsigned __int128 u128;

/* The H723 board setting: TIM13 is 16 bits at 1 MHz (96 MHz / 96), so it
 * wraps every 65.536 ms; the reference is the 1 ms HAL tick, tolerance 2 ms.
 * GENERIC_HZ is a second rate that the module must handle too (it was the
 * rate of the earlier prescaler, 2 MHz), so the rate stays a parameter. */
#define FINE_BITS 16u
#define FINE_HZ UINT32_C(1000000)
#define TICKS_PER_MS UINT32_C(1000)
#define GENERIC_HZ UINT32_C(2000000)
#define TOL_MS 2u

static uint32_t rng_state = 12345u;

static uint32_t rng_next(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

static uint64_t ref_us(uint64_t ticks, uint32_t hz)
{
    return (uint64_t)(((u128)ticks * 1000000u) / hz);
}

static void test_ticks_to_us(void)
{
    CHECK(oamr_tick_clock_ticks_to_us(0u, FINE_HZ) == 0u);
    CHECK(oamr_tick_clock_ticks_to_us(1u, FINE_HZ) == 1u);
    CHECK(oamr_tick_clock_ticks_to_us(3u, FINE_HZ) == 3u);
    CHECK(oamr_tick_clock_ticks_to_us(1000000u, FINE_HZ) == 1000000u);
    CHECK(oamr_tick_clock_ticks_to_us(0u, GENERIC_HZ) == 0u);
    CHECK(oamr_tick_clock_ticks_to_us(1u, GENERIC_HZ) == 0u);
    CHECK(oamr_tick_clock_ticks_to_us(2u, GENERIC_HZ) == 1u);
    CHECK(oamr_tick_clock_ticks_to_us(3u, GENERIC_HZ) == 1u);
    CHECK(oamr_tick_clock_ticks_to_us(2000000u, GENERIC_HZ) == 1000000u);
    CHECK(oamr_tick_clock_ticks_to_us(5u, 0u) == 0u);
    CHECK(oamr_tick_clock_ticks_to_us(UINT64_MAX, 1000000u) == UINT64_MAX);
    CHECK(oamr_tick_clock_ticks_to_us(UINT64_MAX, FINE_HZ) == ref_us(UINT64_MAX, FINE_HZ));
    CHECK(oamr_tick_clock_ticks_to_us(UINT64_MAX, GENERIC_HZ) == ref_us(UINT64_MAX, GENERIC_HZ));
    CHECK(oamr_tick_clock_ticks_to_us(UINT64_MAX, UINT32_MAX) == ref_us(UINT64_MAX, UINT32_MAX));
    CHECK(oamr_tick_clock_ticks_to_us(UINT64_C(1) << 63, 48000000u) ==
          ref_us(UINT64_C(1) << 63, 48000000u));
}

static void test_init_validation(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;

    CHECK(!oamr_tick_clock_init(NULL, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_init(&clock, 8u, 1000u, 1u));
    /* 8 bits at 1 MHz wrap in 256 us: shorter than the 1 ms reference granularity. */
    CHECK(!oamr_tick_clock_init(&clock, 8u, 1000000u, 1u));
    CHECK(oamr_tick_clock_init(&clock, 32u, 1000000u, 2u));
    CHECK(!oamr_tick_clock_init(&clock, 7u, FINE_HZ, TOL_MS));
    CHECK(!oamr_tick_clock_init(&clock, 33u, FINE_HZ, TOL_MS));
    CHECK(!oamr_tick_clock_init(&clock, FINE_BITS, 0u, TOL_MS));
    CHECK(!oamr_tick_clock_init(&clock, FINE_BITS, 1500u + 1u, TOL_MS));
    CHECK(!oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, 0u));
    /* Twice the tolerance must be shorter than one range (65.536 ms at 1 MHz,
     * 32.768 ms at 2 MHz). */
    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, 32u));
    CHECK(!oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, 33u));
    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, GENERIC_HZ, 16u));
    CHECK(!oamr_tick_clock_init(&clock, FINE_BITS, GENERIC_HZ, 17u));
    /* A clock whose init failed refuses to run. */
    CHECK(!oamr_tick_clock_init(&clock, 7u, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 0u, 0u, &now) == OAMR_TICK_INVALID_ARG);
    CHECK(oamr_tick_clock_update_unreferenced(&clock, 0u, &now) == OAMR_TICK_INVALID_ARG);
    CHECK(oamr_tick_clock_update(NULL, 0u, 0u, &now) == OAMR_TICK_INVALID_ARG);
    CHECK(oamr_tick_clock_epoch(NULL) == 0u);
}

static void test_first_sample(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 99u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_epoch(&clock) == 0u);
    CHECK(oamr_tick_clock_update(&clock, 1234u, 5000u, NULL) == OAMR_TICK_INVALID_ARG);
    CHECK(oamr_tick_clock_epoch(&clock) == 0u);
    CHECK(oamr_tick_clock_update(&clock, 0x1234u, 5000u, &now) == OAMR_TICK_STARTED);
    CHECK(now == 1u);
    CHECK(oamr_tick_clock_epoch(&clock) == 1u);
    /* Counter bits above the width are ignored. */
    CHECK(oamr_tick_clock_update(&clock, 0xABCD1234u + 1000u, 5001u, &now) == OAMR_TICK_OK);
    CHECK(now == 1000u);
}

static void test_wrap_with_reference(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 65000u, 1000u, &now) == OAMR_TICK_STARTED);
    /* +10 ms = 10000 ticks: 65000 + 10000 wraps the 16-bit counter (65536). */
    CHECK(oamr_tick_clock_update(&clock, (65000u + 10000u) & 0xFFFFu, 1010u, &now) == OAMR_TICK_OK);
    CHECK(now == 10000u);
    /* A 100 ms stall is 1.5 wraps of the 16-bit counter. */
    CHECK(oamr_tick_clock_update(&clock, (uint32_t)((75000u + 100000u) & 0xFFFFu), 1110u, &now) ==
          OAMR_TICK_OK);
    CHECK(now == 110000u);
    /* A 3 s stall. */
    CHECK(oamr_tick_clock_update(&clock, (uint32_t)((175000u + 3000000u) & 0xFFFFu), 4110u, &now) ==
          OAMR_TICK_OK);
    CHECK(now == 3110000u);
    CHECK(oamr_tick_clock_epoch(&clock) == 1u);
}

static void test_equal_and_tiny_steps(void)
{
    oamr_tick_clock_t clock;
    uint64_t a = 0u;
    uint64_t b = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 10u, 50u, &a) == OAMR_TICK_STARTED);
    CHECK(oamr_tick_clock_update(&clock, 10u, 50u, &b) == OAMR_TICK_OK);
    CHECK(b == a);
    CHECK(oamr_tick_clock_update(&clock, 11u, 50u, &b) == OAMR_TICK_OK);
    CHECK(b == a);
    CHECK(oamr_tick_clock_update(&clock, 12u, 50u, &b) == OAMR_TICK_OK);
    CHECK(b == a + 1u);
}

static void test_reference_wrap(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 0u, 0xFFFFFFF0u, &now) == OAMR_TICK_STARTED);
    /* 32 ms later the 32-bit millisecond tick has wrapped. */
    CHECK(oamr_tick_clock_update(&clock, 32000u & 0xFFFFu, 0x00000010u, &now) == OAMR_TICK_OK);
    CHECK(now == 32000u);
    CHECK(oamr_tick_clock_epoch(&clock) == 1u);
}

static void test_long_stall(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    const uint32_t gap_ms = UINT32_C(0x7FFFFFFF);
    const uint64_t gap_ticks = (uint64_t)gap_ms * TICKS_PER_MS;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 0u, 7u, &now) == OAMR_TICK_STARTED);
    CHECK(oamr_tick_clock_update(&clock, (uint32_t)(gap_ticks & 0xFFFFu), 7u + gap_ms, &now) ==
          OAMR_TICK_OK);
    CHECK(now == ref_us(gap_ticks, FINE_HZ));
    CHECK(oamr_tick_clock_epoch(&clock) == 1u);
}

static void test_reference_backwards(void)
{
    oamr_tick_clock_t clock;
    uint64_t before = 0u;
    uint64_t after = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 0u, 1000u, &before) == OAMR_TICK_STARTED);
    CHECK(oamr_tick_clock_update(&clock, 10000u, 1010u, &before) == OAMR_TICK_OK);
    CHECK(before == 10000u);
    /* The millisecond reference steps back by 1 ms. */
    CHECK(oamr_tick_clock_update(&clock, 11000u, 1009u, &after) == OAMR_TICK_BACKWARDS);
    CHECK(after == before);
    CHECK(oamr_tick_clock_epoch(&clock) == 2u);
    /* Exactly 2^31 ms is also treated as backwards, not as a 24.8 day step. */
    CHECK(oamr_tick_clock_update(&clock, 11000u, 1009u + UINT32_C(0x80000000), &after) ==
          OAMR_TICK_BACKWARDS);
    CHECK(after == before);
    CHECK(oamr_tick_clock_epoch(&clock) == 3u);
    /* The clock continues from the new reference. */
    CHECK(oamr_tick_clock_update(&clock, 13000u, 1009u + UINT32_C(0x80000000) + 2u, &after) ==
          OAMR_TICK_OK);
    CHECK(after == before + 2000u);
    CHECK(clock.discontinuities == 2u);
}

static void test_fine_counter_reset(void)
{
    oamr_tick_clock_t clock;
    uint64_t before = 0u;
    uint64_t after = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 40000u, 100u, &before) == OAMR_TICK_STARTED);
    CHECK(before == 1u);
    /* The timer was re-initialised: the counter reads 0 one millisecond on.
     * The clock advances by the reference's 1 ms and reports the reset. */
    CHECK(oamr_tick_clock_update(&clock, 0u, 101u, &after) == OAMR_TICK_RESYNCED);
    CHECK(after == 1000u);
    CHECK(oamr_tick_clock_epoch(&clock) == 2u);
    CHECK(oamr_tick_clock_update(&clock, 1000u, 102u, &after) == OAMR_TICK_OK);
    CHECK(after == 2000u);
    /* A counter that stops (frozen timer) while the reference runs 48 ms. */
    CHECK(oamr_tick_clock_update(&clock, 1000u, 150u, &after) == OAMR_TICK_RESYNCED);
    CHECK(after == 50000u);
    CHECK(oamr_tick_clock_epoch(&clock) == 3u);
}

static void test_reference_tolerance(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 0u, 100u, &now) == OAMR_TICK_STARTED);
    /* The reference lags by 1.9 ms (a long interrupt hid the 1 ms tick). */
    CHECK(oamr_tick_clock_update(&clock, 10000u, 108u, &now) == OAMR_TICK_OK);
    CHECK(now == 10000u);
    /* Lagging by more than the tolerance is a disagreement. */
    CHECK(oamr_tick_clock_update(&clock, 20000u, 118u - 3u, &now) == OAMR_TICK_RESYNCED);
}

static void test_unreferenced(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    uint64_t held = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update_unreferenced(&clock, 65530u, &now) == OAMR_TICK_STARTED);
    CHECK(oamr_tick_clock_update_unreferenced(&clock, 10u, &now) == OAMR_TICK_OK);
    CHECK(now == 16u);
    CHECK(oamr_tick_clock_update_unreferenced(&clock, 10u + 32767u, &now) == OAMR_TICK_OK);
    held = now;
    CHECK(held == 16u + 32767u);
    /* A step of half a range or more cannot be told from a backwards step. */
    CHECK(oamr_tick_clock_update_unreferenced(&clock, (10u + 32767u + 32768u) & 0xFFFFu, &now) ==
          OAMR_TICK_AMBIGUOUS);
    CHECK(now == held);
    CHECK(oamr_tick_clock_epoch(&clock) == 2u);
    /* Counter moved back by 10 ticks. */
    CHECK(oamr_tick_clock_update_unreferenced(&clock, ((10u + 32767u + 32768u) - 10u) & 0xFFFFu, &now) ==
          OAMR_TICK_AMBIGUOUS);
    CHECK(now == held);
    CHECK(oamr_tick_clock_epoch(&clock) == 3u);
    CHECK(oamr_tick_clock_update_unreferenced(&clock, (((10u + 32767u + 32768u) - 10u) + 1000u) & 0xFFFFu, &now) ==
          OAMR_TICK_OK);
    CHECK(now == held + 1000u);
}

static void test_32_bit_fine_counter(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;

    CHECK(oamr_tick_clock_init(&clock, 32u, 1000000u, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 0xFFFFFF00u, 0u, &now) == OAMR_TICK_STARTED);
    /* 1 ms at 1 MHz is 1000 ticks; the 32-bit counter wraps on the way. */
    CHECK(oamr_tick_clock_update(&clock, 0xFFFFFF00u + 1000u, 1u, &now) == OAMR_TICK_OK);
    CHECK(now == 1000u);
    CHECK(oamr_tick_clock_update_unreferenced(&clock, 0xFFFFFF00u + 1000u + 70000u, &now) ==
          OAMR_TICK_OK);
    CHECK(now == 71000u);
}

static void run_random(uint8_t bits, uint32_t hz)
{
    oamr_tick_clock_t clock;
    const uint32_t k = hz / 1000u;
    const uint32_t mask = bits == 32u ? UINT32_MAX : ((UINT32_C(1) << bits) - 1u);
    uint64_t true_ticks = ((uint64_t)rng_next() << 20) ^ rng_next();
    uint64_t first = true_ticks;
    uint64_t previous = 0u;
    uint64_t now = 0u;
    /* The reference is a tick counter: it can lag the true time by up to 1 ms
     * (an interrupt held off) but a later read is never smaller than an
     * earlier one. */
    uint64_t ref_sent = true_ticks / k;
    unsigned int i;
    unsigned int bad = 0u;
    unsigned int not_monotonic = 0u;

    CHECK(oamr_tick_clock_init(&clock, bits, hz, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, (uint32_t)true_ticks & mask,
                                 (uint32_t)(true_ticks / k), &now) == OAMR_TICK_STARTED);
    previous = now;
    for (i = 0u; i < 200000u; i++) {
        uint32_t pick = rng_next() % 100u;
        uint64_t step;
        uint32_t lag = rng_next() % 2u;
        uint64_t expect;

        if (pick < 70u) {
            step = rng_next() % (uint64_t)(10u * k);
        } else if (pick < 95u) {
            step = rng_next() % (uint64_t)(200u * k);
        } else {
            step = (uint64_t)(rng_next() % 60000u) * k;
        }
        true_ticks += step;
        if ((true_ticks / k) - lag > ref_sent) {
            ref_sent = (true_ticks / k) - lag;
        }
        if (oamr_tick_clock_update(&clock, (uint32_t)true_ticks & mask,
                                   (uint32_t)ref_sent, &now) != OAMR_TICK_OK) {
            bad++;
        }
        expect = ref_us(true_ticks - first, hz);
        if (expect == 0u) {
            expect = 1u;
        }
        if (now != expect) {
            bad++;
        }
        if (now < previous) {
            not_monotonic++;
        }
        previous = now;
    }
    CHECK(bad == 0u);
    CHECK(not_monotonic == 0u);
    CHECK(oamr_tick_clock_epoch(&clock) == 1u);
}

static void test_random_16_bit_1mhz(void)
{
    run_random(16u, FINE_HZ);
}

static void test_random_16_bit_2mhz(void)
{
    run_random(16u, GENERIC_HZ);
}

static void test_random_32_bit_1mhz(void)
{
    run_random(32u, 1000000u);
}

static void test_random_nonmonotonic_input_never_decreases(void)
{
    oamr_tick_clock_t clock;
    uint64_t previous = 0u;
    uint64_t now = 0u;
    unsigned int i;
    unsigned int decreased = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    for (i = 0u; i < 200000u; i++) {
        oamr_tick_status_t status;

        if ((i % 2u) == 0u) {
            status = oamr_tick_clock_update(&clock, rng_next(), rng_next(), &now);
        } else {
            status = oamr_tick_clock_update_unreferenced(&clock, rng_next(), &now);
        }
        if (status == OAMR_TICK_INVALID_ARG || now == 0u || now < previous) {
            decreased++;
        }
        previous = now;
    }
    CHECK(decreased == 0u);
    CHECK(oamr_tick_clock_epoch(&clock) > 1u);
}

static void test_stopped_counter_small_steps_fails(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    uint64_t previous = 0u;
    unsigned int ok_after_stop = 0u;
    unsigned int i;
    unsigned int failed_at = 0u;
    uint32_t ref = 1000u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 500u, ref, &now) == OAMR_TICK_STARTED);
    /* Healthy for a while: 1 ms steps, 1000 fine ticks each. */
    for (i = 0u; i < 100u; i++) {
        ref += 1u;
        CHECK(oamr_tick_clock_update(&clock, (500u + (i + 1u) * 1000u) & 0xFFFFu, ref, &now) ==
              OAMR_TICK_OK);
    }
    previous = now;
    /* TIM13 stops. The HAL tick advances 1 ms per call, so every single step has
     * delta_fine 0 against an expected 1000 ticks: inside the 2 ms tolerance. */
    for (i = 0u; i < 200u; i++) {
        oamr_tick_status_t status;

        ref += 1u;
        status = oamr_tick_clock_update(&clock, (500u + 101u * 1000u) & 0xFFFFu, ref, &now);
        if (status == OAMR_TICK_OK) {
            ok_after_stop++;
        } else if (failed_at == 0u) {
            failed_at = i + 1u;
            CHECK(status == OAMR_TICK_FAILED);
        }
        CHECK(now >= previous);
        previous = now;
    }
    /* The window is 10 x the tolerance, 20 ms: the 20th step completes it. */
    CHECK(failed_at == 20u);
    CHECK(ok_after_stop == 19u);
    CHECK(oamr_tick_clock_failed(&clock));
    CHECK(!oamr_tick_status_ok(OAMR_TICK_FAILED));
    CHECK(oamr_tick_status_ok(OAMR_TICK_OK));
    CHECK(oamr_tick_status_ok(OAMR_TICK_STARTED));
    CHECK(!oamr_tick_status_ok(OAMR_TICK_RESYNCED));
    CHECK(!oamr_tick_status_ok(OAMR_TICK_INVALID_ARG));
    CHECK(!oamr_tick_status_ok((oamr_tick_status_t)99));
}

static void test_failure_is_latched(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    uint64_t before = 0u;
    uint32_t epoch;
    uint32_t fine = 0u;
    uint32_t ref = 10u;
    unsigned int i;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, fine, ref, &now) == OAMR_TICK_STARTED);
    for (i = 0u; i < 40u; i++) {
        ref += 1u;
        if (oamr_tick_clock_update(&clock, fine, ref, &now) == OAMR_TICK_FAILED) {
            break;
        }
    }
    CHECK(oamr_tick_clock_failed(&clock));
    epoch = oamr_tick_clock_epoch(&clock);
    CHECK(epoch == 2u);
    before = now;
    /* The counter comes back and runs correctly: still failed, and the time
     * follows the reference. */
    for (i = 0u; i < 5000u; i++) {
        ref += 1u;
        fine += 1000u;
        CHECK(oamr_tick_clock_update(&clock, fine & 0xFFFFu, ref, &now) == OAMR_TICK_FAILED);
        CHECK(now > before);
        before = now;
    }
    CHECK(oamr_tick_clock_epoch(&clock) == epoch);
    /* A reference step backwards is reported as the failure too, without time. */
    CHECK(oamr_tick_clock_update(&clock, fine & 0xFFFFu, ref - 1u, &now) == OAMR_TICK_FAILED);
    CHECK(now == before);
    CHECK(oamr_tick_clock_epoch(&clock) == epoch);
    CHECK(oamr_tick_clock_failed(&clock));
    /* Only an init clears it. */
    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(!oamr_tick_clock_failed(&clock));
    CHECK(oamr_tick_clock_update(&clock, 0u, 0u, &now) == OAMR_TICK_STARTED);
    CHECK(!oamr_tick_clock_failed(NULL));
}

static void test_stopped_counter_with_zero_or_one_ms_steps(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    uint32_t ref = 77u;
    unsigned int i;
    unsigned int steps_to_fail = 0u;
    unsigned int ref_ms_to_fail = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 1234u, ref, &now) == OAMR_TICK_STARTED);
    for (i = 0u; i < 100000u; i++) {
        uint32_t step = rng_next() % 2u;

        ref += step;
        ref_ms_to_fail += step;
        if (oamr_tick_clock_update(&clock, 1234u, ref, &now) != OAMR_TICK_OK) {
            steps_to_fail = i + 1u;
            break;
        }
    }
    CHECK(steps_to_fail != 0u);
    CHECK(oamr_tick_clock_failed(&clock));
    /* Lost as soon as the window of 20 reference ms is complete. */
    CHECK(ref_ms_to_fail == 20u);
}

static void test_stopped_counter_with_larger_and_mixed_steps(void)
{
    static const uint32_t step_set[] = {1u, 2u, 3u, 5u, 9u, 20u, 21u, 60u};
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    uint32_t ref = 5u;
    unsigned int i;
    unsigned int k;
    unsigned int resynced = 0u;
    unsigned int ok = 0u;
    unsigned int failed = 0u;

    for (k = 0u; k < sizeof step_set / sizeof step_set[0]; k++) {
        unsigned int calls = 0u;
        oamr_tick_status_t last = OAMR_TICK_OK;

        CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
        CHECK(oamr_tick_clock_update(&clock, 4321u, ref, &now) == OAMR_TICK_STARTED);
        for (i = 0u; i < 1000u && last != OAMR_TICK_FAILED; i++) {
            ref += step_set[k];
            last = oamr_tick_clock_update(&clock, 4321u, ref, &now);
            calls++;
        }
        /* Steps above the tolerance (3 ms and more) are RESYNCED, which is a failure
         * for the caller each time; the 1 and 2 ms steps reach the window. */
        if (step_set[k] <= TOL_MS) {
            CHECK(last == OAMR_TICK_FAILED);
            CHECK(oamr_tick_clock_failed(&clock));
            CHECK(calls <= 20u);
        } else {
            CHECK(last != OAMR_TICK_OK);
        }
    }
    /* A disagreeing 5 ms step (RESYNCED) alternating with a 1 ms step that the tolerance
     * accepts must not keep a stopped counter alive: both count in the window. */
    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 4321u, ref, &now) == OAMR_TICK_STARTED);
    for (i = 0u; i < 400u; i++) {
        oamr_tick_status_t status;

        ref += ((i % 2u) == 0u) ? 5u : 1u;
        status = oamr_tick_clock_update(&clock, 4321u, ref, &now);
        if (status == OAMR_TICK_RESYNCED) {
            resynced++;
        } else if (status == OAMR_TICK_OK) {
            ok++;
        } else if (status == OAMR_TICK_FAILED) {
            failed++;
        }
    }
    /* Steps of 5, 1, 5, 1, 5, 1, 5 ms complete the 20 ms window: three OK steps, four
     * RESYNCED, the last of them latches the failure. */
    CHECK(ok == 3u);
    CHECK(resynced == 4u);
    CHECK(failed == 393u);
    CHECK(oamr_tick_clock_failed(&clock));
}

static void test_wrong_rate_fails_and_small_errors_pass(void)
{
    static const uint32_t rate_per_ms[] = {700u, 1300u, 2000u, 500u, 0u};
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    uint32_t ref;
    uint64_t fine;
    unsigned int i;
    unsigned int k;

    /* A counter that is 30 percent slow or fast, or a different multiple of its
     * rate: every step may be inside the 2 ms tolerance, the window is not. */
    for (k = 0u; k < sizeof rate_per_ms / sizeof rate_per_ms[0]; k++) {
        unsigned int failed = 0u;

        ref = 9u;
        fine = 0u;
        CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
        CHECK(oamr_tick_clock_update(&clock, 0u, ref, &now) == OAMR_TICK_STARTED);
        for (i = 0u; i < 100u; i++) {
            ref += 1u;
            fine += rate_per_ms[k];
            if (oamr_tick_clock_update(&clock, (uint32_t)fine & 0xFFFFu, ref, &now) == OAMR_TICK_FAILED) {
                failed++;
            }
        }
        CHECK(failed > 0u);
        CHECK(oamr_tick_clock_failed(&clock));
    }
    /* A counter 1 percent slow or fast (a poor oscillator) and a reference that
     * lags by a millisecond now and then are healthy, for a long time. */
    for (k = 0u; k < 4u; k++) {
        static const uint32_t good_rate[] = {990u, 1010u, 1000u, 1005u};
        unsigned int bad = 0u;

        ref = 3000000u;
        fine = 12345u;
        CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
        CHECK(oamr_tick_clock_update(&clock, (uint32_t)fine & 0xFFFFu, ref, &now) == OAMR_TICK_STARTED);
        for (i = 0u; i < 300000u; i++) {
            ref += 1u;
            fine += good_rate[k];
            if (oamr_tick_clock_update(&clock, (uint32_t)fine & 0xFFFFu, ref, &now) !=
                OAMR_TICK_OK) {
                bad++;
            }
        }
        CHECK(bad == 0u);
        CHECK(!oamr_tick_clock_failed(&clock));
    }
}

static void test_healthy_wrap_and_window_boundaries(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    uint64_t expect = 0u;
    uint32_t ref = 0xFFFFFF00u;
    uint32_t fine = 0xFFFFu - 100u;
    unsigned int i;
    unsigned int bad = 0u;

    /* 1 ms steps with the 16-bit counter wrapping every 65.5 steps, and the 32-bit
     * reference wrapping on the way, for 20 seconds. */
    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, fine, ref, &now) == OAMR_TICK_STARTED);
    for (i = 0u; i < 20000u; i++) {
        ref += 1u;
        fine += 1000u;
        expect += 1000u;
        if (oamr_tick_clock_update(&clock, fine & 0xFFFFu, ref, &now) != OAMR_TICK_OK || now != expect) {
            bad++;
        }
    }
    CHECK(bad == 0u);
    CHECK(oamr_tick_clock_epoch(&clock) == 1u);
    /* Sub-millisecond polling (reference steps of 0 and 1) with an exact counter. */
    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    ref = 500u;
    fine = 0u;
    CHECK(oamr_tick_clock_update(&clock, fine, ref, &now) == OAMR_TICK_STARTED);
    for (i = 0u; i < 400000u; i++) {
        fine += 250u;
        if ((i % 4u) == 3u) {
            ref += 1u;
        }
        if (oamr_tick_clock_update(&clock, fine & 0xFFFFu, ref, &now) != OAMR_TICK_OK) {
            bad++;
        }
    }
    CHECK(bad == 0u);
    /* Long gaps: a 1 s stall (exactly the window many times over) is healthy. */
    for (i = 0u; i < 50u; i++) {
        ref += 1000u;
        fine += 1000000u;
        if (oamr_tick_clock_update(&clock, fine & 0xFFFFu, ref, &now) != OAMR_TICK_OK) {
            bad++;
        }
    }
    CHECK(bad == 0u);
    CHECK(!oamr_tick_clock_failed(&clock));
}

int main(void)
{
    RUN(test_ticks_to_us);
    RUN(test_init_validation);
    RUN(test_first_sample);
    RUN(test_wrap_with_reference);
    RUN(test_equal_and_tiny_steps);
    RUN(test_reference_wrap);
    RUN(test_long_stall);
    RUN(test_reference_backwards);
    RUN(test_fine_counter_reset);
    RUN(test_reference_tolerance);
    RUN(test_unreferenced);
    RUN(test_32_bit_fine_counter);
    RUN(test_random_16_bit_1mhz);
    RUN(test_random_16_bit_2mhz);
    RUN(test_random_32_bit_1mhz);
    RUN(test_random_nonmonotonic_input_never_decreases);
    RUN(test_stopped_counter_small_steps_fails);
    RUN(test_failure_is_latched);
    RUN(test_stopped_counter_with_zero_or_one_ms_steps);
    RUN(test_stopped_counter_with_larger_and_mixed_steps);
    RUN(test_wrong_rate_fails_and_small_errors_pass);
    RUN(test_healthy_wrap_and_window_boundaries);
    return TEST_END();
}

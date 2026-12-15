/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/tick_clock.h"

#include <stddef.h>
#include <stdint.h>

__extension__ typedef unsigned __int128 u128;

/* The H723 board setting: TIM13 is 16 bits at 2 MHz, the reference is the
 * 1 ms HAL tick, tolerance 2 ms. */
#define FINE_BITS 16u
#define FINE_HZ UINT32_C(2000000)
#define TICKS_PER_MS UINT32_C(2000)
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
    CHECK(oamr_tick_clock_ticks_to_us(1u, FINE_HZ) == 0u);
    CHECK(oamr_tick_clock_ticks_to_us(2u, FINE_HZ) == 1u);
    CHECK(oamr_tick_clock_ticks_to_us(3u, FINE_HZ) == 1u);
    CHECK(oamr_tick_clock_ticks_to_us(2000000u, FINE_HZ) == 1000000u);
    CHECK(oamr_tick_clock_ticks_to_us(5u, 0u) == 0u);
    CHECK(oamr_tick_clock_ticks_to_us(UINT64_MAX, 1000000u) == UINT64_MAX);
    CHECK(oamr_tick_clock_ticks_to_us(UINT64_MAX, FINE_HZ) == ref_us(UINT64_MAX, FINE_HZ));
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
    /* Twice the tolerance must be shorter than one range (32.768 ms). */
    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, 16u));
    CHECK(!oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, 17u));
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
    CHECK(oamr_tick_clock_update(&clock, 0xABCD1234u + 2000u, 5001u, &now) == OAMR_TICK_OK);
    CHECK(now == 1000u);
}

static void test_wrap_with_reference(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 65000u, 1000u, &now) == OAMR_TICK_STARTED);
    /* +10 ms = 20000 ticks: 65000 + 20000 wraps the 16-bit counter. */
    CHECK(oamr_tick_clock_update(&clock, (65000u + 20000u) & 0xFFFFu, 1010u, &now) == OAMR_TICK_OK);
    CHECK(now == 10000u);
    /* A 100 ms stall is 3.05 wraps of the 16-bit counter. */
    CHECK(oamr_tick_clock_update(&clock, (uint32_t)((85000u + 200000u) & 0xFFFFu), 1110u, &now) ==
          OAMR_TICK_OK);
    CHECK(now == 110000u);
    /* A 3 s stall. */
    CHECK(oamr_tick_clock_update(&clock, (uint32_t)((285000u + 6000000u) & 0xFFFFu), 4110u, &now) ==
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
    CHECK(oamr_tick_clock_update(&clock, 12u, 50u, &b) == OAMR_TICK_OK);
    CHECK(b == a);
    CHECK(oamr_tick_clock_update(&clock, 14u, 50u, &b) == OAMR_TICK_OK);
    CHECK(b == a + 1u);
}

static void test_reference_wrap(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update(&clock, 0u, 0xFFFFFFF0u, &now) == OAMR_TICK_STARTED);
    /* 32 ms later the 32-bit millisecond tick has wrapped. */
    CHECK(oamr_tick_clock_update(&clock, 64000u & 0xFFFFu, 0x00000010u, &now) == OAMR_TICK_OK);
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
    CHECK(oamr_tick_clock_update(&clock, 20000u, 1010u, &before) == OAMR_TICK_OK);
    CHECK(before == 10000u);
    /* The millisecond reference steps back by 1 ms. */
    CHECK(oamr_tick_clock_update(&clock, 22000u, 1009u, &after) == OAMR_TICK_BACKWARDS);
    CHECK(after == before);
    CHECK(oamr_tick_clock_epoch(&clock) == 2u);
    /* Exactly 2^31 ms is also treated as backwards, not as a 24.8 day step. */
    CHECK(oamr_tick_clock_update(&clock, 22000u, 1009u + UINT32_C(0x80000000), &after) ==
          OAMR_TICK_BACKWARDS);
    CHECK(after == before);
    CHECK(oamr_tick_clock_epoch(&clock) == 3u);
    /* The clock continues from the new reference. */
    CHECK(oamr_tick_clock_update(&clock, 26000u, 1009u + UINT32_C(0x80000000) + 2u, &after) ==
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
    CHECK(oamr_tick_clock_update(&clock, 2000u, 102u, &after) == OAMR_TICK_OK);
    CHECK(after == 2000u);
    /* A counter that stops (frozen timer) while the reference runs 48 ms. */
    CHECK(oamr_tick_clock_update(&clock, 2000u, 150u, &after) == OAMR_TICK_RESYNCED);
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
    CHECK(oamr_tick_clock_update(&clock, 20000u, 108u, &now) == OAMR_TICK_OK);
    CHECK(now == 10000u);
    /* Lagging by more than the tolerance is a disagreement. */
    CHECK(oamr_tick_clock_update(&clock, 40000u, 118u - 3u, &now) == OAMR_TICK_RESYNCED);
}

static void test_unreferenced(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;
    uint64_t held = 0u;

    CHECK(oamr_tick_clock_init(&clock, FINE_BITS, FINE_HZ, TOL_MS));
    CHECK(oamr_tick_clock_update_unreferenced(&clock, 65530u, &now) == OAMR_TICK_STARTED);
    CHECK(oamr_tick_clock_update_unreferenced(&clock, 10u, &now) == OAMR_TICK_OK);
    CHECK(now == 8u);
    CHECK(oamr_tick_clock_update_unreferenced(&clock, 10u + 32767u, &now) == OAMR_TICK_OK);
    held = now;
    CHECK(held == 8u + 16383u);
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
    CHECK(oamr_tick_clock_update_unreferenced(&clock, (((10u + 32767u + 32768u) - 10u) + 2000u) & 0xFFFFu, &now) ==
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

static void test_random_16_bit_2mhz(void)
{
    run_random(16u, FINE_HZ);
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
    RUN(test_random_16_bit_2mhz);
    RUN(test_random_32_bit_1mhz);
    RUN(test_random_nonmonotonic_input_never_decreases);
    return TEST_END();
}

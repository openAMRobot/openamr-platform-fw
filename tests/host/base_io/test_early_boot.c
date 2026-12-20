/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr_board_config.h"

#include <stdint.h>

/*
 * The count that bounds the regulator-ready wait before main() (independent firmware audit,
 * 18 Dec finding H4, and 19 Dec spot-check). The wait itself is naked assembly in
 * system_stm32h7xx.c and is exercised on the real image in Renode and disassembled by
 * tools/ci/check_early_boot.py; here the arithmetic of the count.
 *
 * What the count guarantees is a LOWER bound on the wait: no iteration takes less than
 * OAMR_EARLY_POLL_MIN_CYCLES core cycles and the core clock is at most OAMR_RESET_SYSCLK_MAX_HZ.
 * It gives no upper bound on the time, and these tests do not claim one.
 */

static uint64_t wait_us(uint64_t reads, uint64_t cycles_per_read, uint64_t hz)
{
    return (reads * cycles_per_read * UINT64_C(1000000)) / hz;
}

static void test_count_is_the_minimum_wait_at_the_fastest_clock(void)
{
    CHECK(OAMR_EARLY_PWR_READY_MAX_READS == 643000);
    CHECK(wait_us(OAMR_EARLY_PWR_READY_MAX_READS, OAMR_EARLY_POLL_MIN_CYCLES, OAMR_RESET_SYSCLK_MAX_HZ) ==
          OAMR_EARLY_PWR_READY_MIN_WAIT_US);
}

static void test_three_attempts_then_a_park(void)
{
    /* The count is the upper half marker and a number from 0 to 3 in the lower half (independent firmware audit,
     * 19 Dec round-4 spot-check, answer 13). */
    CHECK(OAMR_EARLY_MAX_ATTEMPTS == 3);
    CHECK((OAMR_EARLY_COUNT_MAGIC & 0xFFFF) == 0);
    CHECK(((OAMR_EARLY_COUNT_MAGIC | OAMR_EARLY_MAX_ATTEMPTS) ^ OAMR_EARLY_COUNT_MAGIC) == OAMR_EARLY_MAX_ATTEMPTS);
    /* Three waits of at least the minimum each, before the park. */
    CHECK(OAMR_EARLY_MAX_ATTEMPTS * OAMR_EARLY_PWR_READY_MIN_WAIT_US >= 30000);
}

static void test_wait_is_at_least_the_minimum_across_the_clock_band(void)
{
    uint64_t hz;
    unsigned int steps = 0u;

    for (hz = OAMR_RESET_SYSCLK_MIN_HZ; hz <= OAMR_RESET_SYSCLK_MAX_HZ; hz += 50000u) {
        CHECK(wait_us(OAMR_EARLY_PWR_READY_MAX_READS, OAMR_EARLY_POLL_MIN_CYCLES, hz) >= OAMR_EARLY_PWR_READY_MIN_WAIT_US);
        steps++;
    }
    CHECK(steps >= 12u);
    /* The nominal clock and the slow end of the band give a longer wait, not a shorter one. */
    CHECK(wait_us(OAMR_EARLY_PWR_READY_MAX_READS, 1u, OAMR_RESET_SYSCLK_NOMINAL_HZ) > OAMR_EARLY_PWR_READY_MIN_WAIT_US);
    CHECK(wait_us(OAMR_EARLY_PWR_READY_MAX_READS, 1u, OAMR_RESET_SYSCLK_MIN_HZ) > OAMR_EARLY_PWR_READY_MIN_WAIT_US);
}

static void test_a_slower_loop_only_lengthens_the_wait(void)
{
    unsigned int cycles;
    uint64_t previous = 0u;

    for (cycles = 1u; cycles <= 40u; cycles++) {
        const uint64_t us = wait_us(OAMR_EARLY_PWR_READY_MAX_READS, cycles, OAMR_RESET_SYSCLK_MAX_HZ);

        CHECK(us >= OAMR_EARLY_PWR_READY_MIN_WAIT_US);
        CHECK(us > previous);
        previous = us;
    }
}

static void test_an_off_by_tolerance_count_would_have_been_caught(void)
{
    /* The earlier count (640,001 reads, computed at the nominal 64 MHz) is shorter than 10 ms at
     * the top of the band, which is why the count is now derived from f_max. */
    CHECK(wait_us(UINT64_C(640001), 1u, OAMR_RESET_SYSCLK_MAX_HZ) < OAMR_EARLY_PWR_READY_MIN_WAIT_US);
    CHECK(wait_us(OAMR_EARLY_PWR_READY_MAX_READS, 1u, OAMR_RESET_SYSCLK_MAX_HZ) >= OAMR_EARLY_PWR_READY_MIN_WAIT_US);
}

int main(void)
{
    RUN(test_count_is_the_minimum_wait_at_the_fastest_clock);
    RUN(test_three_attempts_then_a_park);
    RUN(test_wait_is_at_least_the_minimum_across_the_clock_band);
    RUN(test_a_slower_loop_only_lengthens_the_wait);
    RUN(test_an_off_by_tolerance_count_would_have_been_caught);
    return TEST_END();
}

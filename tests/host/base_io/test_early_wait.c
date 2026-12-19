/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/early_wait.h"
#include "oamr_board_config.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * The bound of the regulator-ready wait that runs before main()
 * (independent firmware audit, 18 Dec, finding H4). The status register is
 * modelled as a function that counts its reads and sets the flag from the
 * n-th read on (or never).
 */

#define FLAG UINT32_C(0x00002000)

static uint32_t reads;
static uint32_t ready_from_read; /* the first read that returns the flag; 0 = never */
static uint32_t other_bits;

static uint32_t fake_csr1(void)
{
    reads++;
    if (ready_from_read != 0u && reads >= ready_from_read) {
        return FLAG | other_bits;
    }
    return other_bits;
}

static bool run(uint32_t ready_at, uint32_t max_polls)
{
    reads = 0u;
    ready_from_read = ready_at;
    return oamr_early_wait_flag(fake_csr1, FLAG, max_polls);
}

static void test_ready_at_once(void)
{
    CHECK(run(1u, 1000u));
    CHECK(reads == 1u);
    CHECK(run(1u, 0u));
    CHECK(reads == 1u);
}

static void test_delayed_ready_within_the_bound(void)
{
    uint32_t n;

    for (n = 1u; n <= 1001u; n++) {
        CHECK(run(n, 1000u));
        CHECK(reads == n);
    }
}

static void test_ready_on_the_last_allowed_read(void)
{
    /* max_polls + 1 reads are made at most: the first plus max_polls repeats. */
    CHECK(run(1001u, 1000u));
    CHECK(reads == 1001u);
    CHECK(run(1u, 0u));
}

static void test_ready_one_read_too_late_fails(void)
{
    CHECK(!run(1002u, 1000u));
    CHECK(reads == 1001u);
    CHECK(!run(2u, 0u));
    CHECK(reads == 1u);
}

static void test_never_ready_is_bounded(void)
{
    static const uint32_t bounds[] = {0u, 1u, 2u, 7u, 1000u, 123456u};
    unsigned int i;

    for (i = 0u; i < sizeof bounds / sizeof bounds[0]; i++) {
        CHECK(!run(0u, bounds[i]));
        CHECK(reads == bounds[i] + 1u);
    }
    /* The largest bound the board uses: finishes, and counts exactly. */
    CHECK(!run(0u, OAMR_EARLY_PWR_READY_MAX_POLLS));
    CHECK(reads == OAMR_EARLY_PWR_READY_MAX_POLLS + 1u);
}

static void test_other_bits_do_not_count(void)
{
    other_bits = ~FLAG;
    CHECK(!run(0u, 50u));
    CHECK(reads == 51u);
    CHECK(run(10u, 50u));
    CHECK(reads == 10u);
    other_bits = 0u;
}

static void test_degenerate_arguments_never_succeed(void)
{
    reads = 0u;
    ready_from_read = 1u;
    CHECK(!oamr_early_wait_flag(0, FLAG, 10u));
    CHECK(!oamr_early_wait_flag(fake_csr1, 0u, 10u));
    CHECK(reads == 0u);
}

static void test_board_bound_is_not_shorter_than_the_design_limit(void)
{
    /* One poll per core cycle at the reset clock is the fastest a poll can be: the
     * wait is at least OAMR_EARLY_PWR_READY_MIN_WAIT_US. */
    const uint64_t min_cycles = (uint64_t)OAMR_EARLY_PWR_READY_MAX_POLLS * OAMR_EARLY_POLL_MIN_CYCLES;
    const uint64_t us_at_one_cycle_per_poll = (min_cycles * UINT64_C(1000000)) / OAMR_RESET_SYSCLK_HZ;

    CHECK(us_at_one_cycle_per_poll >= OAMR_EARLY_PWR_READY_MIN_WAIT_US);
    CHECK(OAMR_EARLY_PWR_READY_MAX_POLLS == UINT32_C(640000));
    /* The bound is far below the boot period of the watchdog that starts later, even at
     * 100 cycles per poll. */
    CHECK(((uint64_t)OAMR_EARLY_PWR_READY_MAX_POLLS * 100u * UINT64_C(1000)) / OAMR_RESET_SYSCLK_HZ <
          OAMR_IWDG_BOOT_TIMEOUT_MS * UINT64_C(2000));
}

int main(void)
{
    RUN(test_ready_at_once);
    RUN(test_delayed_ready_within_the_bound);
    RUN(test_ready_on_the_last_allowed_read);
    RUN(test_ready_one_read_too_late_fails);
    RUN(test_never_ready_is_bounded);
    RUN(test_other_bits_do_not_count);
    RUN(test_degenerate_arguments_never_succeed);
    RUN(test_board_bound_is_not_shorter_than_the_design_limit);
    return TEST_END();
}

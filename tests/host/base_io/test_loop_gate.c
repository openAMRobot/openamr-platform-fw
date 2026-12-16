/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/loop_gate.h"

#include <stddef.h>

static void test_all_required_must_report_and_pass(void)
{
    oamr_loop_gate_t g;
    const uint32_t req = OAMR_LOOP_CHECK_CLOCK | OAMR_LOOP_CHECK_INPUTS;

    oamr_loop_gate_init(&g, req);
    oamr_loop_gate_begin(&g);
    CHECK(!oamr_loop_gate_may_refresh(&g)); /* nothing has run yet */
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    CHECK(!oamr_loop_gate_may_refresh(&g)); /* one of two */
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_INPUTS, true);
    CHECK(oamr_loop_gate_may_refresh(&g));
}

static void test_failed_check_withholds_refresh(void)
{
    oamr_loop_gate_t g;

    oamr_loop_gate_init(&g, OAMR_LOOP_CHECK_CLOCK | OAMR_LOOP_CHECK_SENSE);
    oamr_loop_gate_begin(&g);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_SENSE, false);
    CHECK(!oamr_loop_gate_may_refresh(&g));
    /* A later pass at the same check does not undo the failure of this pass. */
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_SENSE, true);
    CHECK(!oamr_loop_gate_may_refresh(&g));
    /* The next pass starts clean. */
    oamr_loop_gate_begin(&g);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_SENSE, true);
    CHECK(oamr_loop_gate_may_refresh(&g));
}

static void test_unrequired_failure_still_blocks(void)
{
    oamr_loop_gate_t g;

    oamr_loop_gate_init(&g, OAMR_LOOP_CHECK_CLOCK);
    oamr_loop_gate_begin(&g);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    CHECK(oamr_loop_gate_may_refresh(&g));
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_COMMS, false);
    CHECK(!oamr_loop_gate_may_refresh(&g));
}

static void test_previous_pass_does_not_carry_over(void)
{
    oamr_loop_gate_t g;

    oamr_loop_gate_init(&g, OAMR_LOOP_CHECK_CLOCK);
    oamr_loop_gate_begin(&g);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    CHECK(oamr_loop_gate_may_refresh(&g));
    oamr_loop_gate_begin(&g);
    CHECK(!oamr_loop_gate_may_refresh(&g)); /* a pass that runs no check refreshes nothing */
}

static void test_invalid_use_blocks(void)
{
    oamr_loop_gate_t g;

    oamr_loop_gate_init(&g, OAMR_LOOP_CHECK_CLOCK);
    oamr_loop_gate_begin(&g);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    oamr_loop_gate_report(&g, 0u, true);
    CHECK(!oamr_loop_gate_may_refresh(&g));
    oamr_loop_gate_begin(&g);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK | OAMR_LOOP_CHECK_INPUTS, true);
    CHECK(!oamr_loop_gate_may_refresh(&g));
    /* An empty required set never permits a refresh, and NULL is harmless. */
    oamr_loop_gate_init(&g, 0u);
    oamr_loop_gate_begin(&g);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    CHECK(!oamr_loop_gate_may_refresh(&g));
    CHECK(!oamr_loop_gate_may_refresh(NULL));
    oamr_loop_gate_init(NULL, 1u);
    oamr_loop_gate_begin(NULL);
    oamr_loop_gate_report(NULL, 1u, true);
    CHECK(true);
}

static void test_no_refresh_during_init(void)
{
    oamr_loop_gate_t g;

    /* During init no pass has begun: a gate that was only initialised never permits a refresh,
     * whatever it is required to check. */
    oamr_loop_gate_init(&g, OAMR_LOOP_CHECK_CLOCK | OAMR_LOOP_CHECK_INPUTS | OAMR_LOOP_CHECK_SENSE);
    CHECK(!oamr_loop_gate_may_refresh(&g));
    /* Reports made before the first begin do not count towards a pass either once the pass has started. */
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    oamr_loop_gate_begin(&g);
    CHECK(!oamr_loop_gate_may_refresh(&g));
    /* A stalled pass (a forced stall in the debug build, a hang) reports nothing and never refreshes. */
    CHECK(!oamr_loop_gate_may_refresh(&g));
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_CLOCK, true);
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_INPUTS, true);
    CHECK(!oamr_loop_gate_may_refresh(&g)); /* the sense check never reported */
    oamr_loop_gate_report(&g, OAMR_LOOP_CHECK_SENSE, true);
    CHECK(oamr_loop_gate_may_refresh(&g));
}

int main(void)
{
    RUN(test_all_required_must_report_and_pass);
    RUN(test_failed_check_withholds_refresh);
    RUN(test_unrequired_failure_still_blocks);
    RUN(test_previous_pass_does_not_carry_over);
    RUN(test_invalid_use_blocks);
    RUN(test_no_refresh_during_init);
    return TEST_END();
}

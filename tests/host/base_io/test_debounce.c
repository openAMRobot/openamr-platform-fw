/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/debounce.h"

#include <stddef.h>

#define STABLE_US 10000u
#define GAP_US 50000u

static oamr_debounce_t make(void)
{
    oamr_debounce_t d;

    CHECK(oamr_debounce_init(&d, STABLE_US, GAP_US) == OAMR_STATUS_OK);
    return d;
}

static void test_init_validation(void)
{
    oamr_debounce_t d;

    CHECK(oamr_debounce_init(NULL, STABLE_US, GAP_US) == OAMR_STATUS_INVALID);
    CHECK(oamr_debounce_init(&d, 0u, GAP_US) == OAMR_STATUS_INVALID);
    CHECK(oamr_debounce_init(&d, STABLE_US, STABLE_US) == OAMR_STATUS_INVALID);
    CHECK(oamr_debounce_init(&d, STABLE_US, STABLE_US - 1u) == OAMR_STATUS_INVALID);
    /* A failed init leaves an object that never reports a level. */
    CHECK(oamr_debounce_update(&d, true, 1000u, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_UNKNOWN);
    CHECK(oamr_debounce_state(NULL) == OAMR_DEBOUNCE_UNKNOWN);
    CHECK(oamr_debounce_update(NULL, true, 1000u, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_debounce_init(&d, 1u, 2u) == OAMR_STATUS_OK);
}

static void test_start_up_is_unknown_until_stable_once(void)
{
    oamr_debounce_t d = make();
    bool changed = true;
    uint64_t t;

    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_UNKNOWN);
    /* The first sample alone proves nothing. */
    CHECK(oamr_debounce_update(&d, true, 100000u, &changed) == OAMR_STATUS_OK);
    CHECK(!changed);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_UNKNOWN);
    /* Still unknown one microsecond short of the stable time. */
    CHECK(oamr_debounce_update(&d, true, 100000u + STABLE_US - 1u, &changed) == OAMR_STATUS_OK);
    CHECK(!changed);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_UNKNOWN);
    /* Exactly the stable time: accepted. */
    t = 100000u + STABLE_US;
    CHECK(oamr_debounce_update(&d, true, t, &changed) == OAMR_STATUS_OK);
    CHECK(changed);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    CHECK(d.transitions == 1u);
    /* No further change event while the level holds. */
    CHECK(oamr_debounce_update(&d, true, t + 5000u, &changed) == OAMR_STATUS_OK);
    CHECK(!changed);
}

static void test_bounce_is_filtered_and_final_level_accepted(void)
{
    oamr_debounce_t d = make();
    bool changed = false;
    uint64_t t = 1000000u;
    unsigned int i;

    /* Settle high first. */
    (void)oamr_debounce_update(&d, true, t, NULL);
    (void)oamr_debounce_update(&d, true, t + STABLE_US, NULL);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    /* The contact closes with 6 bounces, 0.5 ms apart, then holds low. */
    t += 20000u;
    for (i = 0u; i < 6u; i++) {
        CHECK(oamr_debounce_update(&d, (i % 2u) == 0u ? false : true, t, &changed) == OAMR_STATUS_OK);
        CHECK(!changed);
        CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
        t += 500u;
    }
    CHECK(oamr_debounce_update(&d, false, t, &changed) == OAMR_STATUS_OK);
    CHECK(!changed);
    CHECK(oamr_debounce_update(&d, false, t + STABLE_US - 1u, &changed) == OAMR_STATUS_OK);
    CHECK(!changed);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    CHECK(oamr_debounce_update(&d, false, t + STABLE_US, &changed) == OAMR_STATUS_OK);
    CHECK(changed);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_LOW);
    CHECK(d.glitches == 3u); /* the three false pulses that ended before they were stable */
    CHECK(d.transitions == 2u);
}

static void test_glitch_shorter_than_stable_time_is_ignored(void)
{
    oamr_debounce_t d = make();
    bool changed = false;
    uint64_t t = 500000u;
    unsigned int k;

    (void)oamr_debounce_update(&d, false, t, NULL);
    (void)oamr_debounce_update(&d, false, t + STABLE_US, NULL);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_LOW);
    CHECK(d.transitions == 1u);
    /* A 4 ms high pulse (shorter than the 10 ms stable time), seen by samples
     * at 0, 2, 4 and 6 ms, and then low again. */
    t += 20000u;
    for (k = 0u; k < 8u; k++) {
        bool high = k >= 1u && k <= 2u;

        CHECK(oamr_debounce_update(&d, high, t + (uint64_t)k * 2000u, &changed) == OAMR_STATUS_OK);
        CHECK(!changed);
        CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_LOW);
    }
    CHECK(d.transitions == 1u);
    CHECK(d.glitches == 1u);
    /* A pulse of exactly the stable time is accepted, and the return is a change too. */
    t += 100000u;
    (void)oamr_debounce_update(&d, true, t, NULL);
    CHECK(oamr_debounce_update(&d, true, t + STABLE_US, &changed) == OAMR_STATUS_OK);
    CHECK(changed && oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    (void)oamr_debounce_update(&d, false, t + STABLE_US + 1000u, NULL);
    CHECK(oamr_debounce_update(&d, false, t + 2u * STABLE_US + 1000u, &changed) == OAMR_STATUS_OK);
    CHECK(changed && oamr_debounce_state(&d) == OAMR_DEBOUNCE_LOW);
}

static void test_stuck_input_stays_one_state_for_hours(void)
{
    oamr_debounce_t d = make();
    uint64_t t = 1u;
    uint64_t end = (uint64_t)6u * 3600u * 1000000u; /* six hours of 20 ms passes */
    bool changed = false;
    unsigned int changes = 0u;

    for (; t < end; t += 20000u) {
        CHECK(oamr_debounce_update(&d, false, t, &changed) == OAMR_STATUS_OK);
        if (changed) {
            changes++;
        }
    }
    CHECK(changes == 1u); /* UNKNOWN -> LOW once, then nothing */
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_LOW);
    CHECK(d.transitions == 1u && d.glitches == 0u && d.gaps == 0u);
    /* A 64-bit time well past 2^32 us (71 minutes) is not a problem. */
    CHECK(end > UINT64_C(0xFFFFFFFF));
}

static void test_sampling_gap_returns_to_unknown(void)
{
    oamr_debounce_t d = make();
    bool changed = false;

    (void)oamr_debounce_update(&d, true, 1000u, NULL);
    (void)oamr_debounce_update(&d, true, 1000u + STABLE_US, NULL);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    /* The loop did not sample for 60 ms: that time proves nothing. */
    CHECK(oamr_debounce_update(&d, true, 1000u + STABLE_US + 60000u, &changed) == OAMR_STATUS_OK);
    CHECK(changed);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_UNKNOWN);
    CHECK(d.gaps == 1u);
    CHECK(oamr_debounce_update(&d, true, 1000u + STABLE_US + 60000u + STABLE_US, &changed) == OAMR_STATUS_OK);
    CHECK(changed && oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    /* A gap of exactly max_gap_us is still fine. */
    {
        uint64_t base = 1000u + STABLE_US + 60000u + STABLE_US;

        CHECK(oamr_debounce_update(&d, true, base + GAP_US, &changed) == OAMR_STATUS_OK);
        CHECK(!changed && oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    }
}

static void test_clock_going_backwards_resets(void)
{
    oamr_debounce_t d = make();

    (void)oamr_debounce_update(&d, true, 100000u, NULL);
    (void)oamr_debounce_update(&d, true, 100000u + STABLE_US, NULL);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    CHECK(oamr_debounce_update(&d, true, 100000u, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_UNKNOWN);
    /* It relearns from the next samples. */
    CHECK(oamr_debounce_update(&d, true, 200000u, NULL) == OAMR_STATUS_OK);
    CHECK(oamr_debounce_update(&d, true, 200000u + STABLE_US, NULL) == OAMR_STATUS_OK);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_HIGH);
    oamr_debounce_reset(&d);
    CHECK(oamr_debounce_state(&d) == OAMR_DEBOUNCE_UNKNOWN);
    oamr_debounce_reset(NULL);
}

int main(void)
{
    RUN(test_init_validation);
    RUN(test_start_up_is_unknown_until_stable_once);
    RUN(test_bounce_is_filtered_and_final_level_accepted);
    RUN(test_glitch_shorter_than_stable_time_is_ignored);
    RUN(test_stuck_input_stays_one_state_for_hours);
    RUN(test_sampling_gap_returns_to_unknown);
    RUN(test_clock_going_backwards_resets);
    return TEST_END();
}

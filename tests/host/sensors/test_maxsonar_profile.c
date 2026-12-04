/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/maxsonar_profile.h"
#include "oamr/mb7060.h"

#include <string.h>

static void mb1240_values_unset_until_owner_fills_them(void)
{
    CHECK(strcmp(oamr_maxsonar_mb1240.model, "MB1240") == 0);
    CHECK(!oamr_maxsonar_limits_known(&oamr_maxsonar_mb1240));
    CHECK(oamr_maxsonar_classify(&oamr_maxsonar_mb1240, 100u) == OAMR_MAXSONAR_UNKNOWN);
    CHECK(oamr_maxsonar_reading_timeout_us(&oamr_maxsonar_mb1240, 20000u, 120000u) == 120000u);
}

static void classify_with_test_limits(void)
{
    /* Test values only, not MB1240 datasheet values. */
    oamr_maxsonar_profile_t p = {"test", 20u, 765u, 100000u, 20u, 0.0f};
    CHECK(oamr_maxsonar_limits_known(&p));
    CHECK(oamr_maxsonar_classify(&p, 19u) == OAMR_MAXSONAR_BELOW_MIN);
    CHECK(oamr_maxsonar_classify(&p, 20u) == OAMR_MAXSONAR_IN_RANGE);
    CHECK(oamr_maxsonar_classify(&p, 764u) == OAMR_MAXSONAR_IN_RANGE);
    CHECK(oamr_maxsonar_classify(&p, 765u) == OAMR_MAXSONAR_AT_MAX);
    CHECK(oamr_maxsonar_classify(&p, 999u) == OAMR_MAXSONAR_AT_MAX);
    CHECK(oamr_maxsonar_reading_timeout_us(&p, 20000u, 1u) == 120000u);
    p.max_range_cm = 1000u; /* beyond the 3-digit frame */
    CHECK(!oamr_maxsonar_limits_known(&p));
    p.max_range_cm = 20u;
    CHECK(!oamr_maxsonar_limits_known(&p));
    CHECK(!oamr_maxsonar_limits_known(NULL));
    CHECK(oamr_maxsonar_reading_timeout_us(NULL, 1u, 7u) == 7u);
}

static void shared_receiver_bounds_value(void)
{
    oamr_mb_t mb;
    oamr_mb_sample_t s;
    const uint8_t frame[] = {'R', '9', '9', '9', '\r'};
    size_t i;
    oamr_mb_push_t r = OAMR_MB_PUSH_NONE;

    oamr_mb_init(&mb);
    oamr_mb_arm(&mb);
    for (i = 0; i < sizeof(frame); ++i) {
        r = oamr_mb_push(&mb, frame[i], &s);
    }
    CHECK(r == OAMR_MB_PUSH_SAMPLE && s.range_cm == 999u);
}

int main(void)
{
    RUN(mb1240_values_unset_until_owner_fills_them);
    RUN(classify_with_test_limits);
    RUN(shared_receiver_bounds_value);
    return TEST_END();
}

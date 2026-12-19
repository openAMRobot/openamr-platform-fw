/* SPDX-License-Identifier: MIT */
#include "oamr/stage_seq.h"
#include "test_harness.h"

#include <stddef.h>

typedef struct {
    uint32_t order[OAMR_STAGE_SEQ_MAX];
    uint32_t n;
    uint32_t fail_mask; /* releases of these stages report a failure */
} released_t;

static bool release(void *ctx, uint32_t stage)
{
    released_t *r = (released_t *)ctx;

    r->order[r->n++] = stage;
    return (r->fail_mask & (UINT32_C(1) << stage)) == 0u;
}

static void test_stages_are_created_in_order_only(void)
{
    oamr_stage_seq_t s;

    oamr_stage_seq_init(&s, 9u);
    CHECK(!oamr_stage_seq_any(&s) && oamr_stage_seq_mask(&s) == 0u);
    CHECK(!oamr_stage_seq_created(&s, 1u)); /* skips stage 0 */
    CHECK(oamr_stage_seq_created(&s, 0u));
    CHECK(!oamr_stage_seq_created(&s, 0u)); /* exists already */
    CHECK(!oamr_stage_seq_created(&s, 2u));
    CHECK(oamr_stage_seq_created(&s, 1u));
    CHECK(oamr_stage_seq_mask(&s) == 0x3u && oamr_stage_seq_any(&s));
    CHECK(!oamr_stage_seq_created(&s, 9u)); /* out of range */
    CHECK(oamr_stage_seq_mask(&s) == 0x3u);
}

static void test_a_complete_creation_is_released_in_reverse_order(void)
{
    oamr_stage_seq_t s;
    released_t r = {{0}, 0u, 0u};
    uint32_t i;

    oamr_stage_seq_init(&s, 9u);
    for (i = 0u; i < 9u; i++) {
        CHECK(oamr_stage_seq_created(&s, i));
    }
    CHECK(oamr_stage_seq_mask(&s) == 0x1FFu);
    CHECK(oamr_stage_seq_teardown(&s, release, &r) == 0u);
    CHECK(r.n == 9u);
    for (i = 0u; i < 9u; i++) {
        CHECK(r.order[i] == 8u - i);
    }
    CHECK(!oamr_stage_seq_any(&s));
}

static void test_a_partial_creation_releases_only_what_exists(void)
{
    uint32_t made;

    for (made = 0u; made <= 9u; made++) {
        oamr_stage_seq_t s;
        released_t r = {{0}, 0u, 0u};
        uint32_t i;

        oamr_stage_seq_init(&s, 9u);
        for (i = 0u; i < made; i++) {
            CHECK(oamr_stage_seq_created(&s, i));
        }
        CHECK(oamr_stage_seq_teardown(&s, release, &r) == 0u);
        CHECK(r.n == made);
        for (i = 0u; i < made; i++) {
            CHECK(r.order[i] == made - 1u - i); /* never a stage that was not created */
        }
    }
}

static void test_a_failing_release_is_counted_and_the_teardown_goes_on(void)
{
    oamr_stage_seq_t s;
    released_t r = {{0}, 0u, (UINT32_C(1) << 4) | (UINT32_C(1) << 1)};
    uint32_t i;

    oamr_stage_seq_init(&s, 6u);
    for (i = 0u; i < 6u; i++) {
        CHECK(oamr_stage_seq_created(&s, i));
    }
    CHECK(oamr_stage_seq_teardown(&s, release, &r) == 2u);
    CHECK(r.n == 6u && r.order[0] == 5u && r.order[5] == 0u);
    CHECK(!oamr_stage_seq_any(&s));
}

static void test_a_second_teardown_releases_nothing(void)
{
    oamr_stage_seq_t s;
    released_t r = {{0}, 0u, 0u};

    oamr_stage_seq_init(&s, 4u);
    CHECK(oamr_stage_seq_created(&s, 0u) && oamr_stage_seq_created(&s, 1u));
    CHECK(oamr_stage_seq_teardown(&s, release, &r) == 0u && r.n == 2u);
    CHECK(oamr_stage_seq_teardown(&s, release, &r) == 0u && r.n == 2u);
    CHECK(oamr_stage_seq_created(&s, 0u)); /* a new creation starts again at the first stage */
}

static void test_a_count_that_is_not_valid_creates_nothing(void)
{
    oamr_stage_seq_t s;

    oamr_stage_seq_init(&s, 0u);
    CHECK(!oamr_stage_seq_created(&s, 0u));
    oamr_stage_seq_init(&s, OAMR_STAGE_SEQ_MAX + 1u);
    CHECK(!oamr_stage_seq_created(&s, 0u));
    oamr_stage_seq_init(&s, OAMR_STAGE_SEQ_MAX);
    CHECK(oamr_stage_seq_created(&s, 0u));
    {
        uint32_t i;

        for (i = 1u; i < OAMR_STAGE_SEQ_MAX; i++) {
            CHECK(oamr_stage_seq_created(&s, i));
        }
        CHECK(oamr_stage_seq_mask(&s) == UINT32_MAX);
        CHECK(oamr_stage_seq_teardown(&s, NULL, NULL) == 0u && !oamr_stage_seq_any(&s)); /* no release function: the record is emptied */
    }
}

static void test_null_is_safe(void)
{
    oamr_stage_seq_init(NULL, 3u);
    CHECK(!oamr_stage_seq_created(NULL, 0u));
    CHECK(!oamr_stage_seq_any(NULL) && oamr_stage_seq_mask(NULL) == 0u);
    CHECK(oamr_stage_seq_teardown(NULL, release, NULL) == 0u);
}

int main(void)
{
    RUN(test_stages_are_created_in_order_only);
    RUN(test_a_complete_creation_is_released_in_reverse_order);
    RUN(test_a_partial_creation_releases_only_what_exists);
    RUN(test_a_failing_release_is_counted_and_the_teardown_goes_on);
    RUN(test_a_second_teardown_releases_nothing);
    RUN(test_a_count_that_is_not_valid_creates_nothing);
    RUN(test_null_is_safe);
    return TEST_END();
}

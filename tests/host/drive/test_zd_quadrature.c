/* SPDX-License-Identifier: MIT */
/* Option B: AS5040 quadrature accumulation (direction, wrap, overflow, count
 * jumps, no-edge). */
#include "oamr/zd_quadrature.h"

#include "test_harness.h"

#include <stdint.h>
#include <string.h>

static oamr_zd_quad_t q;

static void init16(bool invert)
{
    oamr_zd_quad_config_t c = {16u, invert, 512u};
    CHECK(oamr_zd_quad_init(&q, &c) == OAMR_STATUS_OK);
}

static void init32(bool invert)
{
    oamr_zd_quad_config_t c = {32u, invert, 512u};
    CHECK(oamr_zd_quad_init(&q, &c) == OAMR_STATUS_OK);
}

static void config_rejected(void)
{
    oamr_zd_quad_config_t c = {16u, false, 0u};
    CHECK(oamr_zd_quad_init(&q, &c) == OAMR_STATUS_INVALID);
    CHECK(oamr_zd_quad_update(&q, 5u, 1u) == OAMR_ZD_QUAD_INVALID);
    c.max_delta_counts = 0x8000u; /* half the 16-bit range: ambiguous */
    CHECK(!oamr_zd_quad_config_valid(&c));
    c.counter_bits = 24u;
    c.max_delta_counts = 10u;
    CHECK(!oamr_zd_quad_config_valid(&c));
    CHECK(oamr_zd_quad_init(&q, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_zd_quad_init(NULL, &c) == OAMR_STATUS_INVALID);
}

static void first_sample_seeds_only(void)
{
    init16(false);
    /* A stale power-on counter value must not become a step. */
    CHECK(oamr_zd_quad_update(&q, 40000u, 1000u) == OAMR_ZD_QUAD_SEEDED);
    CHECK(q.position == 0);
    CHECK(oamr_zd_quad_update(&q, 40010u, 21000u) == OAMR_ZD_QUAD_DELTA);
    CHECK(q.position == 10);
}

static void direction_forward_and_reverse(void)
{
    init16(false);
    (void)oamr_zd_quad_update(&q, 100u, 0u);
    (void)oamr_zd_quad_update(&q, 150u, 20000u);
    CHECK(q.position == 50 && q.last_delta == 50);
    (void)oamr_zd_quad_update(&q, 120u, 40000u);
    CHECK(q.position == 20 && q.last_delta == -30);
}

static void invert_flips_sign(void)
{
    init16(true);
    (void)oamr_zd_quad_update(&q, 100u, 0u);
    (void)oamr_zd_quad_update(&q, 150u, 20000u);
    CHECK(q.position == -50);
}

static void wrap_16_bit_both_ways(void)
{
    init16(false);
    (void)oamr_zd_quad_update(&q, 65530u, 0u);
    CHECK(oamr_zd_quad_update(&q, 4u, 20000u) == OAMR_ZD_QUAD_DELTA);
    CHECK(q.position == 10);
    CHECK(q.wraps == 1u);
    CHECK(oamr_zd_quad_update(&q, 65534u, 40000u) == OAMR_ZD_QUAD_DELTA);
    CHECK(q.position == 4);
    CHECK(q.wraps == 2u);
}

static void wrap_32_bit_both_ways(void)
{
    init32(false);
    (void)oamr_zd_quad_update(&q, 0xFFFFFFF0u, 0u);
    (void)oamr_zd_quad_update(&q, 0x00000010u, 20000u);
    CHECK(q.position == 32);
    (void)oamr_zd_quad_update(&q, 0xFFFFFFF8u, 40000u);
    CHECK(q.position == 8);
    CHECK(q.wraps == 2u);
}

static void raw_above_16_bit_is_masked(void)
{
    init16(false);
    (void)oamr_zd_quad_update(&q, 0x10005u, 0u);
    (void)oamr_zd_quad_update(&q, 0x00007u, 20000u);
    CHECK(q.position == 2);
}

static void position_overflow_wraps_without_ub(void)
{
    uint32_t raw = 0u;
    int i;
    init32(false);
    (void)oamr_zd_quad_update(&q, raw, 0u);
    q.position = INT32_MAX - 5;
    raw += 10u;
    CHECK(oamr_zd_quad_update(&q, raw, 20000u) == OAMR_ZD_QUAD_DELTA);
    CHECK(q.position == INT32_MIN + 4);
    for (i = 0; i < 3; ++i) {
        raw -= 3u;
        (void)oamr_zd_quad_update(&q, raw, (uint64_t)(40000 + i * 20000));
    }
    CHECK(q.position == INT32_MAX - 4);
}

static void count_jump_dropped_and_reseeded(void)
{
    init16(false);
    (void)oamr_zd_quad_update(&q, 1000u, 0u);
    (void)oamr_zd_quad_update(&q, 1100u, 20000u);
    CHECK(oamr_zd_quad_update(&q, 1100u + 513u, 40000u) == OAMR_ZD_QUAD_JUMP);
    CHECK(q.position == 100);
    CHECK(q.jumps == 1u);
    /* Next delta is taken from the jumped value, not from 1100. */
    CHECK(oamr_zd_quad_update(&q, 1100u + 520u, 60000u) == OAMR_ZD_QUAD_DELTA);
    CHECK(q.position == 107);
    /* Exactly the limit is accepted. */
    CHECK(oamr_zd_quad_update(&q, 1620u + 512u, 80000u) == OAMR_ZD_QUAD_DELTA);
    CHECK(oamr_zd_quad_update(&q, 1620u, 100000u) == OAMR_ZD_QUAD_DELTA);
}

static void no_edge_interval(void)
{
    init16(false);
    CHECK(oamr_zd_quad_no_edge_us(&q, 5u) == UINT64_MAX);
    (void)oamr_zd_quad_update(&q, 10u, 1000u);
    CHECK(oamr_zd_quad_no_edge_us(&q, 2000u) == UINT64_MAX); /* seed is not an edge */
    (void)oamr_zd_quad_update(&q, 11u, 21000u);
    (void)oamr_zd_quad_update(&q, 11u, 41000u);
    (void)oamr_zd_quad_update(&q, 11u, 61000u);
    CHECK(oamr_zd_quad_no_edge_us(&q, 61000u) == 40000u);
    CHECK(oamr_zd_quad_no_edge_us(&q, 20000u) == UINT64_MAX); /* clock back */
}

static void reseed_keeps_position(void)
{
    init16(false);
    (void)oamr_zd_quad_update(&q, 10u, 0u);
    (void)oamr_zd_quad_update(&q, 30u, 20000u);
    oamr_zd_quad_reseed(&q);
    CHECK(oamr_zd_quad_update(&q, 9000u, 40000u) == OAMR_ZD_QUAD_SEEDED);
    CHECK(q.position == 20);
}

int main(void)
{
    RUN(config_rejected);
    RUN(first_sample_seeds_only);
    RUN(direction_forward_and_reverse);
    RUN(invert_flips_sign);
    RUN(wrap_16_bit_both_ways);
    RUN(wrap_32_bit_both_ways);
    RUN(raw_above_16_bit_is_masked);
    RUN(position_overflow_wraps_without_ub);
    RUN(count_jump_dropped_and_reseeded);
    RUN(no_edge_interval);
    RUN(reseed_keeps_position);
    return TEST_END();
}

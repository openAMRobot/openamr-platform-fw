/* Foreground I/O budget and telemetry deferral used by the Teensy sketch. */
#include "teensy_zd_budget.h"
#include "test_harness.h"

static void remaining_is_wrap_safe(void)
{
    CHECK(oamr_budget_remaining_us(1000u, 21000u) == 20000u);
    CHECK(oamr_budget_remaining_us(0xFFFFF000u, 0x00000800u) == 0x1800u);
    CHECK(oamr_budget_remaining_us(21000u, 21000u) == 0u);
    CHECK(oamr_budget_remaining_us(21001u, 21000u) == 0u); /* late: nothing fits */
    CHECK(oamr_budget_remaining_us(0x00000100u, 0xFFFFFF00u) == 0u);
}

static void allows_includes_margin(void)
{
    const uint32_t cost = OAMR_COST_RELIABLE_US;
    CHECK(oamr_budget_allows(0u, cost + OAMR_BUDGET_MARGIN_US, cost));
    CHECK(!oamr_budget_allows(1u, cost + OAMR_BUDGET_MARGIN_US, cost));
    CHECK(!oamr_budget_allows(0xFFFFFFF0u, 0x10u, 1u));
    /* The worst single step still fits a full 20 ms control period. */
    CHECK(OAMR_COST_RELIABLE_2FRAG_US + OAMR_BUDGET_MARGIN_US < 20000u);
    CHECK(OAMR_COST_PING_US + OAMR_BUDGET_MARGIN_US < 20000u);
}

static void deferral_keeps_order_and_pending(void)
{
    const uint32_t cost[3] = {14000u, 7000u, 2000u};
    oamr_tlm_queue_t q = {0u, 0u, 0u};
    oamr_tlm_load(&q, 0x7u);
    /* 10 ms left: message 0 does not fit and blocks the cheaper ones. */
    CHECK(oamr_tlm_next(&q, 10000u, 20000u, cost, 3u) == -1);
    CHECK(q.pending == 0x7u && q.deferred == 1u);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 3u) == 0);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 3u) == 1);
    CHECK(oamr_tlm_next(&q, 17500u, 20000u, cost, 3u) == -1); /* 2.5 ms < 3 ms */
    CHECK(oamr_tlm_next(&q, 17000u, 20000u, cost, 3u) == 2);
    CHECK(q.pending == 0u);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 3u) == -1);
    CHECK(q.deferred == 2u);
}

static void new_cycle_replaces_unpublished(void)
{
    const uint32_t cost[2] = {1000u, 1000u};
    oamr_tlm_queue_t q = {0u, 0u, 0u};
    oamr_tlm_load(&q, 0x3u);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 2u) == 0);
    oamr_tlm_load(&q, 0x1u); /* odometry not fresh this cycle: no bit 1 */
    CHECK(q.replaced == 1u && q.pending == 0x1u);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 2u) == 0);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 2u) == -1);
    oamr_tlm_load(&q, 0x2u);
    CHECK(q.replaced == 1u);
}

static void ping_needs_consecutive_misses(void)
{
    uint32_t misses = 0u;
    CHECK(!oamr_ping_lost(&misses, false));
    CHECK(!oamr_ping_lost(&misses, false));
    CHECK(!oamr_ping_lost(&misses, true));
    CHECK(misses == 0u);
    CHECK(!oamr_ping_lost(&misses, false));
    CHECK(!oamr_ping_lost(&misses, false));
    CHECK(oamr_ping_lost(&misses, false));
    CHECK(oamr_ping_lost(&misses, false));
}

int main(void)
{
    RUN(remaining_is_wrap_safe);
    RUN(allows_includes_margin);
    RUN(deferral_keeps_order_and_pending);
    RUN(new_cycle_replaces_unpublished);
    RUN(ping_needs_consecutive_misses);
    return TEST_END();
}

/* SPDX-License-Identifier: MIT */
/*
 * Host tests of the pure parts of the micro-ROS client
 * (boards/stm32/telemetry_image/src): the connection state machine
 * (oamr_uros_sm.c), the static arena (oamr_uros_alloc.c) and the conversion
 * of the status snapshot to published values (oamr_uros_msg.c), compiled
 * unchanged. No micro-ROS library is needed.
 */
#include <math.h>
#include <string.h>

#include "test_harness.h"
#include "oamr/uros_alloc.h"
#include "oamr/uros_sm.h"
#include "oamr/uros_time.h"

/* ---- state machine ---- */
static void waits_for_the_agent_and_retries(void)
{
    oamr_uros_sm_t m;
    oamr_uros_sm_init(&m);
    CHECK(m.state == OAMR_UROS_WAIT_AGENT);
    unsigned pings = 0u;
    for (unsigned i = 0u; i < 3u * OAMR_UROS_RETRY_PERIODS; i++)
    {
        const oamr_uros_action_t a = oamr_uros_sm_step(&m);
        CHECK(a == OAMR_UROS_DO_PING || a == OAMR_UROS_DO_NOTHING);
        if (a == OAMR_UROS_DO_PING)
        {
            pings++;
            oamr_uros_sm_ping(&m, false);
        }
    }
    CHECK(pings == 3u && m.state == OAMR_UROS_WAIT_AGENT && m.sessions == 0u);
}

static oamr_uros_sm_t running(void)
{
    oamr_uros_sm_t m;
    oamr_uros_sm_init(&m);
    CHECK(oamr_uros_sm_step(&m) == OAMR_UROS_DO_PING);
    oamr_uros_sm_ping(&m, true);
    CHECK(m.state == OAMR_UROS_CREATE && oamr_uros_sm_step(&m) == OAMR_UROS_DO_CREATE);
    oamr_uros_sm_created(&m, true);
    CHECK(m.state == OAMR_UROS_RUN && m.sessions == 1u);
    return m;
}

static void runs_publishes_and_pings_once_per_second(void)
{
    oamr_uros_sm_t m = running();
    unsigned publish = 0u, ping = 0u;
    for (unsigned i = 0u; i < 3u * OAMR_UROS_PING_PERIODS; i++)
    {
        const oamr_uros_action_t a = oamr_uros_sm_step(&m);
        CHECK(a == OAMR_UROS_DO_PUBLISH || a == OAMR_UROS_DO_PUBLISH_PING);
        publish++;
        if (a == OAMR_UROS_DO_PUBLISH_PING)
        {
            ping++;
            oamr_uros_sm_ping(&m, true);
        }
    }
    CHECK(publish == 30u && ping == 3u && m.state == OAMR_UROS_RUN);
}

static void destroys_on_loss_and_reconnects(void)
{
    oamr_uros_sm_t m = running();
    for (unsigned restart = 1u; restart <= 4u; restart++) {
        unsigned failed = 0u;
        for (unsigned i = 0u; m.state == OAMR_UROS_RUN && i < 10u * OAMR_UROS_PING_PERIODS; i++) {
            if (oamr_uros_sm_step(&m) == OAMR_UROS_DO_PUBLISH_PING) {
                oamr_uros_sm_ping(&m, false);
                failed++;
            }
            CHECK(failed <= OAMR_UROS_PING_LOSS);
        }
        CHECK(failed == OAMR_UROS_PING_LOSS && m.state == OAMR_UROS_DESTROY);
        CHECK(m.losses == restart);
        CHECK(oamr_uros_sm_step(&m) == OAMR_UROS_DO_DESTROY);
        oamr_uros_sm_destroyed(&m);
        CHECK(m.state == OAMR_UROS_WAIT_AGENT);
        CHECK(oamr_uros_sm_step(&m) == OAMR_UROS_DO_PING);
        oamr_uros_sm_ping(&m, true);
        CHECK(oamr_uros_sm_step(&m) == OAMR_UROS_DO_CREATE);
        oamr_uros_sm_created(&m, true);
        CHECK(m.state == OAMR_UROS_RUN && m.sessions == restart + 1u);
    }
}

static void one_answered_ping_clears_the_loss_count(void)
{
    oamr_uros_sm_t m = running();
    bool answer = false;
    for (unsigned i = 0u; i < 10u * OAMR_UROS_PING_PERIODS; i++)
    {
        if (oamr_uros_sm_step(&m) == OAMR_UROS_DO_PUBLISH_PING)
        {
            oamr_uros_sm_ping(&m, answer); /* alternate: never OAMR_UROS_PING_LOSS in a row */
            answer = !answer;
        }
    }
    CHECK(m.state == OAMR_UROS_RUN && m.losses == 0u);
}

static void creation_failure_tears_down(void)
{
    oamr_uros_sm_t m;
    oamr_uros_sm_init(&m);
    (void)oamr_uros_sm_step(&m);
    oamr_uros_sm_ping(&m, true);
    (void)oamr_uros_sm_step(&m);
    oamr_uros_sm_created(&m, false);
    CHECK(m.state == OAMR_UROS_DESTROY && m.create_failures == 1u && m.sessions == 0u);
    /* results outside their state change nothing */
    oamr_uros_sm_created(&m, true);
    oamr_uros_sm_ping(&m, true);
    CHECK(m.state == OAMR_UROS_DESTROY);
    CHECK(strcmp(oamr_uros_state_name(m.state), "destroy") == 0);
}

/* ---- arena ---- */
static void arena_is_bounded_and_reset(void)
{
    static uint8_t mem[256];
    oamr_arena_t a;
    oamr_arena_init(&a, mem + 1, sizeof(mem) - 1u); /* misaligned on purpose */
    void *p = oamr_arena_alloc(&a, 10u);
    CHECK(p != NULL && ((uintptr_t)p % 8u) == 0u);
    uint8_t *z = oamr_arena_zalloc(&a, 4u, 4u);
    CHECK(z != NULL && z[0] == 0u && z[15] == 0u);
    memset(p, 0xAB, 10u);
    uint8_t *q = oamr_arena_realloc(&a, p, 40u);
    CHECK(q != NULL && q[0] == 0xABu && q[9] == 0xABu && a.frees == 1u);
    CHECK(oamr_arena_realloc(&a, q, 8u) == q);
    CHECK(oamr_arena_alloc(&a, 1000u) == NULL && a.failures == 1u);
    while (oamr_arena_alloc(&a, 16u) != NULL)
    {
    }
    CHECK(a.failures == 2u && a.used <= a.cap);
    const size_t hw = a.high_water;
    oamr_arena_reset(&a);
    CHECK(a.used == 0u && a.high_water == hw && a.resets == 1u);
    CHECK(oamr_arena_alloc(&a, 16u) != NULL);
    CHECK(oamr_arena_zalloc(&a, (size_t)-1, 4u) == NULL);
    CHECK(oamr_arena_alloc(&a, 0u) == NULL);
}

/* ---- values ---- */
static void epoch_changes_preserve_capture_age_and_sample_identity(void)
{
    oamr_uros_time_t clock = {0};
    uint64_t published = 0u;
    uint64_t stamp = 0u;
    const uint64_t epoch = UINT64_C(1700000000000000);

    CHECK(!oamr_uros_time_sample(&clock, true, 10u, 20u, &published, &stamp));
    CHECK(oamr_uros_time_sync(&clock, 20u, epoch));
    CHECK(!oamr_uros_time_sample(&clock, true, 10u, 30u, &published, &stamp));
    CHECK(!oamr_uros_time_sample(&clock, false, 25u, 30u, &published, &stamp));
    CHECK(!oamr_uros_time_sample(&clock, true, 31u, 30u, &published, &stamp));
    CHECK(oamr_uros_time_sample(&clock, true, 25u, 30u, &published, &stamp));
    CHECK(stamp == epoch + 5u);
    CHECK(!oamr_uros_time_sample(&clock, true, 25u, 40u, &published, &stamp));

    CHECK(oamr_uros_time_sync(&clock, 40u, epoch - 1000u));
    CHECK(oamr_uros_time_sample(&clock, true, 35u, 42u, &published, &stamp));
    CHECK(stamp == epoch - 1005u);
    clock = (oamr_uros_time_t){0};
    CHECK(!oamr_uros_time_sample(&clock, true, 45u, 50u, &published, &stamp));
    CHECK(oamr_uros_time_sync(&clock, 55u, epoch + 1000u));
    CHECK(!oamr_uros_time_sample(&clock, true, 45u, 56u, &published, &stamp));
    CHECK(oamr_uros_time_sample(&clock, true, 55u, 56u, &published, &stamp));
    CHECK(stamp == epoch + 1000u);
}

int main(void)
{
    RUN(epoch_changes_preserve_capture_age_and_sample_identity);
    RUN(waits_for_the_agent_and_retries);
    RUN(runs_publishes_and_pings_once_per_second);
    RUN(destroys_on_loss_and_reconnects);
    RUN(one_answered_ping_clears_the_loss_count);
    RUN(creation_failure_tears_down);
    RUN(arena_is_bounded_and_reset);
    return TEST_END();
}

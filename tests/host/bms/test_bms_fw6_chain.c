/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "bms_test_frames.h"
#include "oamr/battery_fw6.h"
#include "oamr/bms_daly.h"

#include <stddef.h>

/*
 * The whole chain as the board runs it, on a simulated clock: the poll scheduler, a fake BMS that answers a query one
 * millisecond later (or not), the decoder with its freshness rule, and FW-6 with the A input. The main loop runs every 8 ms.
 */

#define P 1000000u
#define LOOP_US 8000u
#define REPLY_LATENCY_US 1000u

typedef struct {
    oamr_bms_daly_t bms;
    oamr_bms_poll_t poll;
    oamr_fw6_t fw6;
    uint64_t now;
    bool answers;
    bool freeze_life;
    uint16_t pack_dv;
    uint16_t current_raw;
    uint8_t life;
    bool reply_pending;
    uint64_t reply_at;
    bool a_valid;
    uint32_t a_mv;
    uint32_t queries;
    uint32_t replies;
    uint64_t last_reply_us;
    uint64_t first_stale_us;
} rig_t;

static void rig_init(rig_t *r)
{
    oamr_bms_daly_config_t c = bms_test_config();
    oamr_fw6_config_t f = {22400u, 500u, 1000u, 200u};

    (void)memset(r, 0, sizeof(*r));
    r->now = 5000u;
    CHECK(oamr_bms_daly_init(&r->bms, &c, r->now) == OAMR_STATUS_OK);
    CHECK(oamr_bms_poll_init(&r->poll, P) == OAMR_STATUS_OK);
    CHECK(oamr_fw6_init(&r->fw6, &f) == OAMR_STATUS_OK);
    r->answers = true;
    r->pack_dv = 256u;
    r->current_raw = 30000u;
    r->a_valid = true;
    r->a_mv = 25600u;
}

static void rig_step(rig_t *r)
{
    oamr_fw6_input_t in;
    uint32_t mv = 0u;
    oamr_bms_health_t health;

    r->now += LOOP_US;
    if (r->reply_pending && r->now >= r->reply_at) {
        oamr_can_frame_t f;

        if (!r->freeze_life) {
            r->life = (uint8_t)(r->life + 1u);
        }
        f = bms_test_total0(r->pack_dv, r->current_raw, 800u, r->life);
        CHECK(oamr_bms_daly_on_frame(&r->bms, &f, r->reply_at) == OAMR_BMS_FRAME_ACCEPTED);
        r->reply_pending = false;
        r->replies++;
        r->last_reply_us = r->reply_at;
    }
    if (oamr_bms_poll_due(&r->poll, r->now, true, true)) {
        oamr_bms_poll_sent(&r->poll, r->now);
        r->queries++;
        if (r->answers) {
            r->reply_pending = true;
            r->reply_at = r->now + REPLY_LATENCY_US;
        }
    }
    health = oamr_bms_daly_health(&r->bms, r->now);
    in.bms_valid = oamr_bms_daly_pack_mv(&r->bms, r->now, &mv);
    in.bms_mv = mv;
    in.bms_stale = (health == OAMR_BMS_HEALTH_STALE);
    in.a_valid = r->a_valid;
    in.a_mv = r->a_mv;
    (void)oamr_fw6_update(&r->fw6, &in);
    if (in.bms_stale && r->first_stale_us == 0u) {
        r->first_stale_us = r->now;
    }
}

static void rig_run(rig_t *r, uint64_t duration_us)
{
    uint64_t end = r->now + duration_us;

    while (r->now < end) {
        rig_step(r);
    }
}

static void test_a_healthy_bms_is_polled_once_per_period_and_nothing_is_flagged(void)
{
    rig_t r;

    rig_init(&r);
    rig_run(&r, 10u * P + 100000u);
    CHECK(r.queries == 11u); /* the first one at the start and one per period after it */
    CHECK(r.replies == 11u || r.replies == 10u);
    CHECK(r.fw6.state.faults == 0u && !r.fw6.state.motion_inhibit);
    CHECK(r.fw6.state.source == OAMR_FW6_SOURCE_BMS && r.fw6.state.voltage_mv == 25600u);
    CHECK(r.first_stale_us == 0u);
}

static void test_three_missed_periods_make_the_bms_stale_and_a_takes_over(void)
{
    rig_t r;
    uint64_t stopped;

    rig_init(&r);
    rig_run(&r, 5u * P);
    CHECK(!r.fw6.state.motion_inhibit);
    r.answers = false;
    r.reply_pending = false;
    stopped = r.last_reply_us;
    rig_run(&r, P + 500000u);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_BMS_STALE) == 0u); /* 2.5 periods after the last reply: not yet */
    rig_run(&r, 2u * P);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_BMS_STALE) != 0u);
    CHECK(r.fw6.state.motion_inhibit);
    CHECK(r.fw6.state.source == OAMR_FW6_SOURCE_A && r.fw6.state.voltage_mv == 25600u);
    /* the fault came 3 periods plus at most one loop pass after the last reply, and not before */
    CHECK(r.first_stale_us > stopped + 3u * P);
    CHECK(r.first_stale_us <= stopped + 3u * P + LOOP_US);
    CHECK(r.queries == 9u); /* the queries kept going, one per period, while the BMS was silent */
    r.answers = true; /* the BMS comes back */
    rig_run(&r, 2u * P);
    CHECK(r.fw6.state.faults == 0u && r.fw6.state.source == OAMR_FW6_SOURCE_BMS);
}

static void test_a_frozen_life_counter_gives_the_same_fault(void)
{
    rig_t r;

    rig_init(&r);
    rig_run(&r, 4u * P);
    CHECK(!r.fw6.state.motion_inhibit);
    r.freeze_life = true; /* the BMS answers every query with the same Life */
    rig_run(&r, 3u * P + 100000u);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_BMS_STALE) != 0u);
    CHECK(r.fw6.state.motion_inhibit);
    CHECK(r.replies >= 7u); /* the replies did arrive */
    CHECK(r.bms.stats.life_repeats >= 3u);
    r.freeze_life = false;
    rig_run(&r, 1u * P + 50000u);
    CHECK(r.fw6.state.faults == 0u);
}

static void test_low_battery_from_the_bms_with_hysteresis(void)
{
    rig_t r;

    rig_init(&r);
    rig_run(&r, 3u * P);
    r.a_mv = 22500u; /* A agrees with the BMS below */
    r.pack_dv = 225u; /* 22.5 V: above the threshold */
    rig_run(&r, 2u * P);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_LOW_BATTERY) == 0u);
    r.pack_dv = 224u; /* 22.4 V: at the threshold */
    r.a_mv = 22400u;
    rig_run(&r, 2u * P);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_LOW_BATTERY) != 0u);
    CHECK(r.fw6.state.motion_inhibit);
    r.pack_dv = 228u; /* 22.8 V: above the threshold, inside the band */
    r.a_mv = 22800u;
    rig_run(&r, 2u * P);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_LOW_BATTERY) != 0u);
    r.pack_dv = 229u; /* 22.9 V: the recovery point */
    r.a_mv = 22900u;
    rig_run(&r, 2u * P);
    CHECK(r.fw6.state.faults == 0u && !r.fw6.state.motion_inhibit);
}

static void test_low_battery_is_seen_on_a_when_the_bms_is_gone(void)
{
    rig_t r;

    rig_init(&r);
    rig_run(&r, 3u * P);
    r.answers = false;
    r.reply_pending = false;
    rig_run(&r, 4u * P);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_BMS_STALE) != 0u);
    r.a_mv = 22300u;
    rig_run(&r, 100000u);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_LOW_BATTERY) != 0u);
    CHECK(r.fw6.state.source == OAMR_FW6_SOURCE_A);
    r.a_valid = false; /* no A either: unknown, inhibited */
    rig_run(&r, 100000u);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_NO_VOLTAGE) != 0u && r.fw6.state.motion_inhibit);
}

static void test_bms_and_a_that_disagree(void)
{
    rig_t r;

    rig_init(&r);
    rig_run(&r, 3u * P);
    r.a_mv = 26700u; /* BMS 25.6 V: 1.1 V apart, the limit is 1.0 V */
    rig_run(&r, 100000u);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_DISAGREE) != 0u);
    CHECK(r.fw6.state.motion_inhibit && r.fw6.state.source == OAMR_FW6_SOURCE_BMS);
    r.a_mv = 25600u;
    rig_run(&r, 100000u);
    CHECK(r.fw6.state.faults == 0u);
}

static void test_no_query_is_sent_when_the_bus_is_not_healthy(void)
{
    oamr_bms_poll_t p;
    uint64_t t;
    uint32_t sent = 0u;

    CHECK(oamr_bms_poll_init(&p, P) == OAMR_STATUS_OK);
    for (t = 0u; t < 20u * P; t += LOOP_US) {
        bool healthy = (t < 5u * P) || (t >= 15u * P); /* bus-off between 5 s and 15 s */

        if (oamr_bms_poll_due(&p, t, healthy, true)) {
            oamr_bms_poll_sent(&p, t);
            sent++;
        }
    }
    CHECK(sent == 5u + 1u + 4u); /* t = 0 to 4 s, one right after the bus came back at 15 s, then 16 to 19 s */
}

int main(void)
{
    RUN(test_a_healthy_bms_is_polled_once_per_period_and_nothing_is_flagged);
    RUN(test_three_missed_periods_make_the_bms_stale_and_a_takes_over);
    RUN(test_a_frozen_life_counter_gives_the_same_fault);
    RUN(test_low_battery_from_the_bms_with_hysteresis);
    RUN(test_low_battery_is_seen_on_a_when_the_bms_is_gone);
    RUN(test_bms_and_a_that_disagree);
    RUN(test_no_query_is_sent_when_the_bus_is_not_healthy);
    return TEST_END();
}

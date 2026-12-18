/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "bms_test_frames.h"
#include "oamr/bms_daly.h"

#include <stddef.h>

#define P 1000000u /* the poll period of the tests, 1 s */
#define T0 1000000u

static oamr_bms_daly_t make_with(bool require_life)
{
    oamr_bms_daly_t bms;
    oamr_bms_daly_config_t c = bms_test_config();

    c.require_life_progress = require_life;
    CHECK(oamr_bms_daly_init(&bms, &c, T0) == OAMR_STATUS_OK);
    return bms;
}

static void reply(oamr_bms_daly_t *bms, uint8_t life, uint64_t at_us)
{
    oamr_can_frame_t f = bms_test_total0(256u, 30000u, 500u, life);

    CHECK(oamr_bms_daly_on_frame(bms, &f, at_us) == OAMR_BMS_FRAME_ACCEPTED);
}

static void test_never_heard_is_waiting_then_stale_after_three_periods(void)
{
    oamr_bms_daly_t bms = make_with(true);
    uint32_t mv = 123u;

    CHECK(oamr_bms_daly_stale_limit_us(&bms) == 3u * P);
    CHECK(oamr_bms_daly_health(&bms, T0) == OAMR_BMS_HEALTH_WAITING);
    CHECK(oamr_bms_daly_health(&bms, T0 + 3u * P) == OAMR_BMS_HEALTH_WAITING); /* exactly 3 periods: not yet */
    CHECK(oamr_bms_daly_health(&bms, T0 + 3u * P + 1u) == OAMR_BMS_HEALTH_STALE);
    CHECK(!oamr_bms_daly_pack_mv(&bms, T0, &mv));
    CHECK(mv == 0u);
    CHECK(!oamr_bms_daly_pack_mv(&bms, T0, NULL));
    CHECK(oamr_bms_daly_health(NULL, T0) == OAMR_BMS_HEALTH_STALE);
    CHECK(oamr_bms_daly_stale_limit_us(NULL) == 0u);
    /* a clock that is behind the start is not trusted */
    CHECK(oamr_bms_daly_health(&bms, T0 - 1u) == OAMR_BMS_HEALTH_STALE);
}

static void test_replies_keep_it_fresh_and_three_missed_periods_make_it_stale(void)
{
    oamr_bms_daly_t bms = make_with(true);
    uint32_t mv = 0u;
    uint64_t t = T0 + 5000u;

    reply(&bms, 1u, t);
    CHECK(oamr_bms_daly_health(&bms, t) == OAMR_BMS_HEALTH_FRESH);
    CHECK(oamr_bms_daly_pack_mv(&bms, t, &mv) && mv == 25600u);
    reply(&bms, 2u, t + P);
    reply(&bms, 3u, t + 2u * P);
    CHECK(oamr_bms_daly_health(&bms, t + 2u * P + 2u * P) == OAMR_BMS_HEALTH_FRESH);
    /* the last reply is at t + 2P; replies stop: fresh for 3 more periods, stale after */
    CHECK(oamr_bms_daly_health(&bms, t + 2u * P + 3u * P) == OAMR_BMS_HEALTH_FRESH);
    CHECK(oamr_bms_daly_health(&bms, t + 2u * P + 3u * P + 1u) == OAMR_BMS_HEALTH_STALE);
    CHECK(!oamr_bms_daly_pack_mv(&bms, t + 2u * P + 3u * P + 1u, &mv));
    /* a new reply makes it fresh again at once */
    reply(&bms, 4u, t + 6u * P);
    CHECK(oamr_bms_daly_health(&bms, t + 6u * P) == OAMR_BMS_HEALTH_FRESH);
}

static void test_a_frozen_life_counter_is_not_fresh(void)
{
    oamr_bms_daly_t bms = make_with(true);
    uint64_t t = T0 + 1000u;
    unsigned k;

    reply(&bms, 77u, t);
    CHECK(oamr_bms_daly_health(&bms, t) == OAMR_BMS_HEALTH_FRESH);
    /* the BMS answers every period, with the same Life every time */
    for (k = 1u; k <= 3u; ++k) {
        reply(&bms, 77u, t + k * P);
        CHECK(oamr_bms_daly_health(&bms, t + k * P) == OAMR_BMS_HEALTH_FRESH); /* still inside 3 periods of the last progress */
    }
    CHECK(bms.stats.life_repeats == 3u);
    CHECK(oamr_bms_daly_health(&bms, t + 3u * P + 1u) == OAMR_BMS_HEALTH_STALE);
    reply(&bms, 77u, t + 4u * P);
    CHECK(oamr_bms_daly_health(&bms, t + 4u * P) == OAMR_BMS_HEALTH_STALE);
    /* the frozen replies kept coming, so the data are there, but they are not a sign of life */
    CHECK(bms.total0.valid && bms.total0.rx_us == t + 4u * P);
    {
        uint32_t mv = 0u;

        CHECK(!oamr_bms_daly_pack_mv(&bms, t + 4u * P, &mv));
    }
    /* the Life counter moves again: fresh at once */
    reply(&bms, 78u, t + 5u * P);
    CHECK(oamr_bms_daly_health(&bms, t + 5u * P) == OAMR_BMS_HEALTH_FRESH);
}

static void test_life_wraps_and_any_change_is_progress(void)
{
    oamr_bms_daly_t bms = make_with(true);
    uint64_t t = T0;

    reply(&bms, 254u, t += 1000u);
    reply(&bms, 255u, t += P);
    reply(&bms, 0u, t += P); /* the rolling counter wraps */
    CHECK(bms.stats.life_repeats == 0u);
    CHECK(bms.last_progress_us == t);
    reply(&bms, 0u, t + P);
    CHECK(bms.stats.life_repeats == 1u);
    CHECK(bms.last_progress_us == t); /* unchanged */
    reply(&bms, 9u, t + 2u * P); /* a jump is a change too: the step size is not known */
    CHECK(bms.last_progress_us == t + 2u * P);
}

static void test_a_frame_of_another_data_id_is_no_sign_of_life(void)
{
    oamr_bms_daly_t bms = make_with(true);
    const uint8_t b[8] = {0x0C, 0xF9, 0x03, 0x0C, 0xCB, 0x05, 0x00, 0x2E};
    oamr_can_frame_t f = bms_test_frame(0x04u, 1u, b, 8u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, T0 + 10u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(oamr_bms_daly_health(&bms, T0 + 10u) == OAMR_BMS_HEALTH_WAITING);
    CHECK(oamr_bms_daly_health(&bms, T0 + 3u * P + 1u) == OAMR_BMS_HEALTH_STALE);
}

static void test_life_check_can_be_switched_off(void)
{
    oamr_bms_daly_t bms = make_with(false);
    uint64_t t = T0 + 1000u;

    reply(&bms, 5u, t);
    reply(&bms, 5u, t + 2u * P);
    reply(&bms, 5u, t + 4u * P);
    CHECK(oamr_bms_daly_health(&bms, t + 4u * P) == OAMR_BMS_HEALTH_FRESH);
    CHECK(bms.stats.life_repeats == 0u);
    CHECK(oamr_bms_daly_health(&bms, t + 7u * P + 1u) == OAMR_BMS_HEALTH_STALE);
}

static void test_restart_forgets_the_times_and_the_life(void)
{
    oamr_bms_daly_t bms = make_with(true);

    reply(&bms, 5u, T0 + 100u);
    CHECK(oamr_bms_daly_health(&bms, T0 + 100u) == OAMR_BMS_HEALTH_FRESH);
    oamr_bms_daly_restart(&bms, 50u); /* the clock was reset */
    CHECK(oamr_bms_daly_health(&bms, 50u) == OAMR_BMS_HEALTH_WAITING);
    CHECK(oamr_bms_daly_health(&bms, 50u + 3u * P + 1u) == OAMR_BMS_HEALTH_STALE);
    reply(&bms, 5u, 60u); /* the same Life as before the restart counts: nothing is remembered */
    CHECK(oamr_bms_daly_health(&bms, 60u) == OAMR_BMS_HEALTH_FRESH);
    CHECK(bms.stats.life_repeats == 0u);
    oamr_bms_daly_restart(NULL, 0u);
}

static void test_poll_first_query_is_due_at_once_then_every_period(void)
{
    oamr_bms_poll_t p;
    uint64_t t;
    unsigned sent = 0u;

    CHECK(oamr_bms_poll_init(NULL, P) == OAMR_STATUS_INVALID);
    CHECK(oamr_bms_poll_init(&p, 0u) == OAMR_STATUS_INVALID);
    CHECK(oamr_bms_poll_init(&p, P) == OAMR_STATUS_OK);
    CHECK(oamr_bms_poll_due(&p, 5u, true, true));
    oamr_bms_poll_sent(&p, 5u);
    CHECK(!oamr_bms_poll_due(&p, 6u, true, true));
    CHECK(!oamr_bms_poll_due(&p, 5u + P - 1u, true, true));
    CHECK(oamr_bms_poll_due(&p, 5u + P, true, true));
    /* the loop runs every 8 ms: the schedule does not drift */
    for (t = 5u; t < 10u * P + 5u + 1u; t += 8000u) {
        if (oamr_bms_poll_due(&p, t, true, true)) {
            oamr_bms_poll_sent(&p, t);
            sent++;
        }
    }
    CHECK(sent == 10u); /* the one at t = 5 was already counted before the loop; 10 more in 10 periods */
    CHECK(p.sent == 11u);
    CHECK(p.next_due_us <= 5u + 12u * P);
    CHECK(!oamr_bms_poll_due(NULL, 0u, true, true));
}

static void test_poll_waits_while_the_bus_is_unhealthy_and_never_bursts(void)
{
    oamr_bms_poll_t p;
    uint64_t t;
    unsigned sent = 0u;

    CHECK(oamr_bms_poll_init(&p, P) == OAMR_STATUS_OK);
    oamr_bms_poll_sent(&p, 0u);
    /* the bus is bus-off for 10 periods: nothing is due and one skipped episode is counted */
    for (t = P; t <= 10u * P; t += 10000u) {
        CHECK(!oamr_bms_poll_due(&p, t, false, true));
    }
    CHECK(p.skipped_unhealthy == 1u);
    CHECK(p.sent == 1u);
    /* the bus is back: one query, not ten */
    CHECK(oamr_bms_poll_due(&p, 10u * P + 10000u, true, true));
    oamr_bms_poll_sent(&p, 10u * P + 10000u);
    CHECK(!oamr_bms_poll_due(&p, 10u * P + 10001u, true, true));
    CHECK(!oamr_bms_poll_due(&p, 10u * P + 10000u + P - 1u, true, true));
    CHECK(oamr_bms_poll_due(&p, 10u * P + 10000u + P, true, true));
    /* the previous query has not left the controller: no second one is queued */
    oamr_bms_poll_sent(&p, 10u * P + 10000u + P);
    for (t = 11u * P + 10000u; t <= 15u * P; t += 10000u) {
        if (oamr_bms_poll_due(&p, t, true, false)) {
            sent++;
        }
    }
    CHECK(sent == 0u);
    CHECK(p.skipped_unhealthy == 2u);
    /* restart (clock discontinuity): due again at once */
    oamr_bms_poll_restart(&p);
    CHECK(oamr_bms_poll_due(&p, 1u, true, true));
    oamr_bms_poll_restart(NULL);
}

int main(void)
{
    RUN(test_never_heard_is_waiting_then_stale_after_three_periods);
    RUN(test_replies_keep_it_fresh_and_three_missed_periods_make_it_stale);
    RUN(test_a_frozen_life_counter_is_not_fresh);
    RUN(test_life_wraps_and_any_change_is_progress);
    RUN(test_a_frame_of_another_data_id_is_no_sign_of_life);
    RUN(test_life_check_can_be_switched_off);
    RUN(test_restart_forgets_the_times_and_the_life);
    RUN(test_poll_first_query_is_due_at_once_then_every_period);
    RUN(test_poll_waits_while_the_bus_is_unhealthy_and_never_bursts);
    return TEST_END();
}

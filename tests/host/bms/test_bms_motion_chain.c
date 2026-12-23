/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "bms_test_frames.h"
#include "oamr/battery_fw6.h"
#include "oamr/bms_daly.h"
#include "oamr/motion_supervisor.h"

#include <stddef.h>
#include <string.h>

/*
 * FW-6 into the motion supervisor, as the board wires it (board_motion.c: battery_inhibit = board_bms_motion_inhibit()), on a simulated clock: the BMS decoder with
 * its freshness rule, FW-6 with the A input, and the supervisor with a small model of the drive. Owner, 18 Dec: a STALE BMS quick-stops an enabled drive even
 * when A is fresh and healthy (A still gives a voltage); the stale fault is reported; an enable is refused while any FW-6 fault remains; after the recovery a
 * fresh enable is needed. The low-A case is tested as well.
 */

#define P 1000000u
#define LOOP_US 8000u

typedef struct {
    oamr_bms_daly_t bms;
    oamr_bms_poll_t poll;
    oamr_fw6_t fw6;
    oamr_motion_t sup;
    oamr_motion_inputs_t in;
    uint64_t now;
    bool answers;
    bool reply_pending;
    uint64_t reply_at;
    uint8_t life;
    uint16_t pack_dv;
    bool a_valid;
    uint32_t a_mv;
    uint16_t statusword;
    unsigned n_cw;
    uint16_t last_cw;
} rig_t;

static rig_t *cur;

static bool sim_cw(void *ctx, uint16_t cw)
{
    (void)ctx;
    cur->last_cw = cw;
    cur->n_cw++;
    switch (cw) {
    case OAMR_CW_SHUTDOWN:
        cur->statusword = 0x0031u;
        break;
    case OAMR_CW_SWITCH_ON:
        cur->statusword = 0x0033u;
        break;
    case OAMR_CW_ENABLE_OPERATION:
        cur->statusword = 0x0037u;
        break;
    case OAMR_CW_QUICK_STOP:
        cur->statusword = 0x0017u;
        break;
    case OAMR_CW_DISABLE_VOLTAGE:
        cur->statusword = 0x0050u;
        break;
    default:
        break;
    }
    return true;
}

static bool sim_zero(void *ctx)
{
    (void)ctx;
    return true;
}

static void rig_init(rig_t *r)
{
    oamr_bms_daly_config_t c = bms_test_config();
    oamr_fw6_config_t f = {22400u, 500u, 1000u, 200u};
    const oamr_motion_config_t mc = {200000u, 400000u, 100000u};
    const oamr_motion_ops_t ops = {sim_cw, sim_zero, NULL, NULL, NULL};

    (void)memset(r, 0, sizeof(*r));
    cur = r;
    r->now = 5000u;
    CHECK(oamr_bms_daly_init(&r->bms, &c, r->now) == OAMR_STATUS_OK);
    CHECK(oamr_bms_poll_init(&r->poll, P) == OAMR_STATUS_OK);
    CHECK(oamr_fw6_init(&r->fw6, &f) == OAMR_STATUS_OK);
    oamr_motion_init(&r->sup, &mc, &ops);
    r->answers = true;
    r->pack_dv = 256u;
    r->a_valid = true;
    r->a_mv = 25600u;
    r->statusword = 0x0050u;
    r->in.y32 = OAMR_Y32_STATE_CLOSED;
    r->in.host_alive = true;
    r->in.cmd_fresh = true;
    r->in.readback_match = true;
    r->in.rulings_approved = true;
    r->in.zlac_hb_alive = true;
    r->in.feedback_valid = true;
    r->in.statusword_valid = true;
    r->in.bus_ok = true;
    r->in.config_ok = true;
    r->in.drive_configured = true;
    r->in.wheels_stopped = true;
}

/* One main-loop pass of 8 ms: the BMS, FW-6 and the supervisor, in the order of board_loop_service(). */
static void rig_step(rig_t *r, bool enable_request)
{
    oamr_fw6_input_t fin;
    uint32_t mv = 0u;

    cur = r;
    r->now += LOOP_US;
    if (r->reply_pending && r->now >= r->reply_at) {
        oamr_can_frame_t f;

        r->life = (uint8_t)(r->life + 1u);
        f = bms_test_total0(r->pack_dv, 30000u, 800u, r->life);
        CHECK(oamr_bms_daly_on_frame(&r->bms, &f, r->reply_at) == OAMR_BMS_FRAME_ACCEPTED);
        r->reply_pending = false;
    }
    if (oamr_bms_poll_due(&r->poll, r->now, true, true)) {
        oamr_bms_poll_sent(&r->poll, r->now);
        if (r->answers) {
            r->reply_pending = true;
            r->reply_at = r->now + 1000u;
        }
    }
    (void)memset(&fin, 0, sizeof(fin));
    fin.bms_valid = oamr_bms_daly_pack_mv(&r->bms, r->now, &mv);
    fin.bms_mv = mv;
    fin.bms_stale = (oamr_bms_daly_health(&r->bms, r->now) == OAMR_BMS_HEALTH_STALE);
    fin.a_valid = r->a_valid;
    fin.a_mv = r->a_mv;
    (void)oamr_fw6_update(&r->fw6, &fin);

    r->in.now_us = r->now;
    r->in.statusword = r->statusword;
    r->in.enable_edge = enable_request;
    r->in.battery_inhibit = r->fw6.state.motion_inhibit;
    oamr_motion_tick(&r->sup, &r->in);
}

static void rig_run(rig_t *r, uint64_t duration_us)
{
    uint64_t end = r->now + duration_us;

    while (r->now < end) {
        rig_step(r, false);
    }
}

/* Until FW-6 inhibits motion (at most 6 s); the supervisor has taken the inhibit in that same pass. */
static void rig_until_inhibit(rig_t *r)
{
    uint64_t end = r->now + 6u * P;

    while (r->now < end && !r->fw6.state.motion_inhibit) {
        rig_step(r, false);
    }
    CHECK(r->fw6.state.motion_inhibit);
}

static void rig_enabled(rig_t *r)
{
    unsigned i;

    rig_run(r, 5u * P); /* the BMS answers, FW-6 is ready and clear */
    CHECK(!r->fw6.state.motion_inhibit && r->fw6.state.faults == 0u);
    rig_step(r, true);
    for (i = 0u; i < 100u && r->sup.state != OAMR_MOTION_ENABLED; ++i) {
        rig_step(r, false);
    }
    CHECK(r->sup.state == OAMR_MOTION_ENABLED && oamr_motion_permit(&r->sup));
}

static void test_a_stale_bms_with_a_normal_quick_stops_and_nothing_restarts(void)
{
    rig_t r;
    unsigned before;

    rig_init(&r);
    rig_enabled(&r);
    r.in.wheels_stopped = false; /* moving */
    r.answers = false; /* the BMS goes silent; A stays at 25.6 V, fresh and healthy */
    r.reply_pending = false;
    rig_run(&r, 2u * P);
    CHECK(r.fw6.state.faults == 0u && r.sup.state == OAMR_MOTION_ENABLED); /* not yet: fewer than three periods since the last reply */
    rig_until_inhibit(&r);
    CHECK(r.fw6.state.faults == OAMR_FW6_FAULT_BMS_STALE); /* the stale fault, and only that: A is normal */
    CHECK(r.fw6.state.motion_inhibit && r.fw6.state.source == OAMR_FW6_SOURCE_A && r.fw6.state.voltage_mv == 25600u);
    CHECK(r.sup.cause == OAMR_STOP_BATTERY && r.sup.stop_type == OAMR_STOP_TYPE_QUICK_STOP);
    CHECK(r.sup.state == OAMR_MOTION_STOPPING && !oamr_motion_permit(&r.sup));
    CHECK(r.statusword == 0x0017u); /* the quick stop was sent while the robot was moving */
    r.in.wheels_stopped = true;
    rig_run(&r, P / 2u);
    CHECK(r.sup.state == OAMR_MOTION_DISABLED && r.statusword == 0x0050u);
    /* An enable request while any FW-6 fault remains is refused and consumed. */
    before = r.n_cw;
    rig_step(&r, true);
    CHECK(r.sup.state == OAMR_MOTION_DISABLED && (r.sup.last_reject & OAMR_REJECT_BATTERY) != 0u && r.n_cw == before);
    /* The BMS comes back: the fault clears, and nothing moves until a fresh enable. */
    r.answers = true;
    rig_run(&r, 3u * P);
    CHECK(r.fw6.state.faults == 0u && !r.fw6.state.motion_inhibit && r.fw6.state.source == OAMR_FW6_SOURCE_BMS);
    rig_run(&r, 10u * P);
    CHECK(r.sup.state == OAMR_MOTION_DISABLED && r.n_cw == before);
    rig_step(&r, true);
    CHECK(r.sup.state == OAMR_MOTION_ENABLING);
}

static void test_a_low_a_with_a_stale_bms_stops_the_same_way(void)
{
    rig_t r;

    rig_init(&r);
    rig_enabled(&r);
    r.in.wheels_stopped = false;
    r.answers = false;
    r.reply_pending = false;
    r.a_mv = 22000u; /* A is low as well: the disagreement with the fresh BMS stops the robot first, the stale fault follows */
    rig_until_inhibit(&r);
    CHECK(r.sup.cause == OAMR_STOP_BATTERY && r.sup.stop_type == OAMR_STOP_TYPE_QUICK_STOP && r.sup.state == OAMR_MOTION_STOPPING);
    rig_run(&r, 5u * P);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_BMS_STALE) != 0u);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_LOW_BATTERY) != 0u && r.fw6.state.source == OAMR_FW6_SOURCE_A);
    CHECK(r.sup.cause == OAMR_STOP_BATTERY && r.sup.stop_type == OAMR_STOP_TYPE_QUICK_STOP && r.sup.state == OAMR_MOTION_DISABLED);
    r.answers = true;
    r.a_mv = 25600u;
    rig_run(&r, 4u * P);
    CHECK(r.fw6.state.faults == 0u);
    CHECK(r.sup.state == OAMR_MOTION_DISABLED); /* no restart by itself */
    rig_step(&r, true);
    CHECK(r.sup.state == OAMR_MOTION_ENABLING);
}

static void test_a_low_battery_that_both_sources_show_is_a_battery_stop(void)
{
    rig_t r;

    rig_init(&r);
    rig_enabled(&r);
    r.in.wheels_stopped = false;
    r.pack_dv = 220u; /* the BMS and A both show 22.0 V */
    r.a_mv = 22000u;
    rig_run(&r, 2u * P);
    CHECK((r.fw6.state.faults & OAMR_FW6_FAULT_LOW_BATTERY) != 0u);
    CHECK(r.sup.cause == OAMR_STOP_BATTERY && r.sup.stop_type == OAMR_STOP_TYPE_QUICK_STOP);
}

int main(void)
{
    RUN(test_a_stale_bms_with_a_normal_quick_stops_and_nothing_restarts);
    RUN(test_a_low_a_with_a_stale_bms_stops_the_same_way);
    RUN(test_a_low_battery_that_both_sources_show_is_a_battery_stop);
    return TEST_END();
}

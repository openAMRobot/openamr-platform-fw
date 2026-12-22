/* SPDX-License-Identifier: MIT */
/*
 * The stronger stop gets an element ACROSS STOP EPISODES (independent firmware audit, 20 Dec round-5 closing check, finding "B3"): the board's CAN files, the real tracker and the real supervisor
 * against a model of the FDCAN controller. Stop frames of an earlier episode that are still queued (nothing has gone out: a stuck bus) must not take the elements that the next episode's stop
 * needs. The class: every stop frame of every episode - the quick stop, the zero targets, the disable voltage - and its retries. Admission is capacity, not latency: a stuck bus delays every frame.
 */
#include "test_harness.h"

#include "board_can.h"
#include "fake_fdcan.h"
#include "oamr/motion_supervisor.h"
#include "oamr_drive_config.h"

#include <string.h>

#define US 1u
#define MS 1000u
#define T0 UINT64_C(1000000)

static oamr_co_frame_t cw_frame(uint16_t cw)
{
    oamr_co_frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = 0x600u + OAMR_ZLAC_NODE_ID;
    f.dlc = 8u;
    f.data[0] = 0x2Bu;
    f.data[1] = 0x40u;
    f.data[2] = 0x60u;
    f.data[4] = (uint8_t)(cw & 0xFFu);
    f.data[5] = (uint8_t)(cw >> 8);
    return f;
}

static oamr_co_frame_t zero_frame(void)
{
    oamr_co_frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = 0x300u + OAMR_ZLAC_NODE_ID;
    f.dlc = 8u;
    return f;
}

static oamr_co_frame_t sdo_read(uint8_t sub)
{
    oamr_co_frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = 0x600u + OAMR_ZLAC_NODE_ID;
    f.dlc = 8u;
    f.data[0] = 0x40u;
    f.data[1] = 0x41u;
    f.data[2] = 0x60u;
    f.data[3] = sub;
    return f;
}

static void statusword_arrives(uint16_t sw)
{
    uint8_t d[8] = {0};

    d[0] = (uint8_t)(sw & 0xFFu);
    d[1] = (uint8_t)(sw >> 8);
    fake_rx_arrive(FAKE_FDCAN1, 0x180u + OAMR_ZLAC_NODE_ID, d, 2u, true);
}

static uint64_t refused_full(void)
{
    return board_can_tx_record[BOARD_CAN_TX_REC_REFUSED_FULL];
}

static oamr_motion_t sup;
static uint32_t last_req;

static bool ops_cw(void *ctx, uint16_t cw)
{
    oamr_co_frame_t f = cw_frame(cw);

    (void)ctx;
    return board_can1_send_ex(&f, &last_req);
}

static bool ops_zero(void *ctx)
{
    oamr_co_frame_t f = zero_frame();

    (void)ctx;
    board_can1_mark_stop_zero(true);
    (void)board_can1_send(NULL, &f);
    board_can1_mark_stop_zero(false);
    return true;
}

static uint32_t ops_last(void *ctx)
{
    (void)ctx;
    return last_req;
}

static oamr_motion_tx_t ops_tx(void *ctx, uint32_t request, uint64_t *tx_us)
{
    (void)ctx;
    switch (board_can1_tx_outcome(request, tx_us)) {
    case BOARD_CAN1_TX_DONE:
        return OAMR_MOTION_TX_DONE;
    case BOARD_CAN1_TX_PENDING:
        return OAMR_MOTION_TX_PENDING;
    case BOARD_CAN1_TX_LOST:
    default:
        return OAMR_MOTION_TX_LOST;
    }
}

static oamr_motion_inputs_t in;
static uint16_t shown_sw;
static uint64_t shown_sw_us;

static void healthy(void)
{
    (void)memset(&in, 0, sizeof(in));
    in.y32 = OAMR_Y32_STATE_CLOSED;
    in.host_alive = true;
    in.cmd_fresh = true;
    in.readback_match = true;
    in.rulings_approved = true;
    in.zlac_hb_alive = true;
    in.feedback_valid = true;
    in.statusword_valid = true;
    in.bus_ok = true;
    in.config_ok = true;
    in.drive_configured = true;
    in.wheels_stopped = false;
}

static void pass(void)
{
    oamr_co_frame_t f;
    uint64_t rx_us = 0u;
    const uint64_t now = fake_vt;

    while (board_can1_pop(&f, &rx_us)) {
        if (f.id == 0x180u + OAMR_ZLAC_NODE_ID && f.dlc == 2u) {
            shown_sw = (uint16_t)((uint16_t)f.data[0] | ((uint16_t)f.data[1] << 8));
            shown_sw_us = (rx_us > now) ? now : rx_us;
        }
    }
    in.now_us = now;
    in.statusword = shown_sw;
    in.statusword_us = shown_sw_us;
    in.statusword_valid = true;
    in.drive_session = 1u;
    oamr_motion_tick(&sup, &in);
}

static void start_supervisor_enabled(void)
{
    const oamr_motion_config_t cfg = {200u * MS, 400u * MS, 100u * MS};
    const oamr_motion_ops_t ops = {ops_cw, ops_zero, NULL, ops_last, ops_tx};

    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, T0);
    (void)memset(&can1_stats, 0, sizeof(can1_stats));
    CHECK(board_can1_start());
    oamr_motion_init(&sup, &cfg, &ops);
    healthy();
    last_req = 0u;
    sup.state = OAMR_MOTION_ENABLED;
    sup.enabled_us = T0;
    sup.cause = OAMR_STOP_NONE;
    shown_sw = 0x0037u;
    shown_sw_us = T0 - 5u * MS;
    fake_vt = T0;
    pass();
}

static void fill_with_routine_frames(void)
{
    unsigned i;

    for (i = 0u; i < 16u; ++i) {
        oamr_co_frame_t f = sdo_read((uint8_t)i);

        if (!board_can1_send(NULL, &f)) {
            break;
        }
    }
}

/* The first escalation of an episode: a controlled stop (the quick stop and its zero targets), then an immediate cause (the disable voltage). */
static void first_episode_escalation(void)
{
    in.host_alive = false;
    fake_vt += 20u * MS;
    pass();
    in.y32 = OAMR_Y32_STATE_OPEN;
    in.host_alive = true;
    fake_vt += 20u * MS;
    pass();
}

/* The audit's probe: five routine frames and the first escalation fill the FIFO, nothing completes; the drive shows switch on disabled; a fresh enable; Y32 opens again. The adopted disable
 * keeps its own acceptance time (finding F2, 22 Dec follow-up check). */
static void test_a_new_episode_finds_room_for_its_disable_with_the_old_stop_frames_still_queued(void)
{
    uint64_t accepted_us;

    start_supervisor_enabled();
    fill_with_routine_frames();
    first_episode_escalation();
    CHECK(sup.state == OAMR_MOTION_DISABLING && sup.disable_request != 0u);
    CHECK(refused_full() == 0u);
    accepted_us = sup.disable_cw_us;
    CHECK(accepted_us != 0u);
    fake_vt += 20u * MS;
    statusword_arrives(0x0050u); /* the drive reports switch on disabled although nothing has gone out */
    pass();
    CHECK(sup.state == OAMR_MOTION_DISABLED);
    in.y32 = OAMR_Y32_STATE_CLOSED;
    shown_sw = 0x0050u;
    in.enable_edge = true;
    fake_vt += 20u * MS;
    pass();
    in.enable_edge = false;
    CHECK(sup.state == OAMR_MOTION_ENABLING);
    in.y32 = OAMR_Y32_STATE_OPEN; /* the new episode */
    fake_vt += 20u * MS;
    pass();
    CHECK(sup.state == OAMR_MOTION_DISABLING);
    CHECK(refused_full() == 0u); /* a stop frame was refused FULL */
    CHECK(!sup.disable_pending && sup.disable_request != 0u);
    CHECK(sup.disable_cw_us == accepted_us && sup.stop_cw_us == accepted_us && sup.first_frame_us == accepted_us);
}

static void test_a_new_episode_finds_room_for_its_quick_stop_with_the_old_stop_frames_still_queued(void)
{
    start_supervisor_enabled();
    fill_with_routine_frames();
    first_episode_escalation();
    fake_vt += 20u * MS;
    statusword_arrives(0x0050u);
    pass();
    CHECK(sup.state == OAMR_MOTION_DISABLED);
    in.y32 = OAMR_Y32_STATE_CLOSED;
    shown_sw = 0x0037u; /* a later enable, reached: the next stop is a controlled one */
    sup.state = OAMR_MOTION_ENABLED;
    sup.cause = OAMR_STOP_NONE;
    in.host_alive = false;
    fake_vt += 20u * MS;
    pass();
    CHECK(sup.state == OAMR_MOTION_STOPPING);
    CHECK(refused_full() == 0u);
    CHECK(!sup.qs_pending && sup.qs_request != 0u);
}

/* Random episodes: the bus is stuck for long stretches and works for others; routine traffic, the drive's status frames, Y32, the host heartbeat and enable requests change at random. No stop
 * frame is ever refused FULL, whatever the sequence of episodes, escalations and retries. */
static uint32_t rng_state = 99991u;

static uint32_t rnd(uint32_t n)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return (rng_state >> 8) % n;
}

static uint16_t drive_state;
static unsigned wire_seen;

static void drive_follows_the_wire(void)
{
    while (wire_seen < fake_wire_count(FAKE_FDCAN1)) {
        const uint32_t id = fake_wire_id(FAKE_FDCAN1, wire_seen);
        const uint8_t *d = fake_wire_data(FAKE_FDCAN1, wire_seen);

        wire_seen++;
        if (id == 0x600u + OAMR_ZLAC_NODE_ID && d[0] == 0x2Bu && d[1] == 0x40u && d[2] == 0x60u) {
            const uint16_t cw = (uint16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));

            if (cw == 0x0006u) {
                drive_state = 0x0021u;
            } else if (cw == 0x0007u) {
                drive_state = 0x0023u;
            } else if (cw == 0x000Fu) {
                drive_state = 0x0027u;
            } else if (cw == 0x0000u || cw == 0x0080u) {
                drive_state = 0x0050u;
            } else if (cw == 0x0002u && drive_state == 0x0027u) {
                drive_state = 0x0017u;
            }
            statusword_arrives(drive_state);
        }
    }
}

static unsigned wire_controlwords(uint16_t *cw, unsigned max)
{
    unsigned i;
    unsigned n = 0u;

    for (i = 0u; i < fake_wire_count(FAKE_FDCAN1) && n < max; ++i) {
        const uint8_t *d = fake_wire_data(FAKE_FDCAN1, i);

        if (fake_wire_id(FAKE_FDCAN1, i) == 0x600u + OAMR_ZLAC_NODE_ID && d[0] == 0x2Bu && d[1] == 0x40u && d[2] == 0x60u) {
            cw[n++] = (uint16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));
        }
    }
    return n;
}

/* The 22 Dec follow-up check, "room in the FIFO": the same sequence without the routine frames, so that the shutdown of the fresh enable fits behind the queued disable. No command of the enable
 * sequence reaches the bus after the stop of the new episode: the drive ends switch on disabled. */
static void test_no_enable_command_drains_after_the_stop_of_the_new_episode(void)
{
    uint16_t cw[16];
    unsigned n;
    unsigned i;
    uint32_t cancels;

    start_supervisor_enabled();
    drive_state = 0x0037u;
    wire_seen = 0u;
    first_episode_escalation();
    CHECK(sup.state == OAMR_MOTION_DISABLING && sup.disable_request != 0u);
    fake_vt += 20u * MS;
    statusword_arrives(0x0050u);
    pass();
    CHECK(sup.state == OAMR_MOTION_DISABLED);
    in.y32 = OAMR_Y32_STATE_CLOSED;
    shown_sw = 0x0050u;
    in.enable_edge = true;
    fake_vt += 20u * MS;
    pass();
    in.enable_edge = false;
    CHECK(sup.state == OAMR_MOTION_ENABLING && sup.last_cw == 0x0006u); /* the shutdown is queued behind the old disable */
    cancels = board_can_tx_record[BOARD_CAN_TX_REC_CANCEL_REQUESTS];
    in.y32 = OAMR_Y32_STATE_OPEN;
    fake_vt += 20u * MS;
    pass();
    CHECK(sup.state == OAMR_MOTION_DISABLING && !sup.disable_pending);
    CHECK(board_can_tx_record[BOARD_CAN_TX_REC_CANCEL_REQUESTS] == cancels + 1u); /* the shutdown */
    CHECK(refused_full() == 0u);
    for (i = 0u; i < 20u; ++i) { /* the bus works again */
        while (fake_bus_start(FAKE_FDCAN1)) {
            fake_bus_finish(FAKE_FDCAN1);
        }
        drive_follows_the_wire();
        fake_vt += 5u * MS;
        pass();
    }
    n = wire_controlwords(cw, 16u);
    CHECK(n == 3u);
    CHECK(n >= 3u && cw[0] == 0x0002u && cw[1] == 0x0000u && cw[2] == 0x0000u);
    for (i = 0u; i < n; ++i) {
        CHECK(cw[i] != 0x0006u);
    }
    CHECK(drive_state == 0x0050u);
    CHECK(sup.state == OAMR_MOTION_DISABLED);
    CHECK(sup.disable_tx_us >= sup.disable_cw_us && sup.disable_cw_us >= sup.stop_us);
}

static void run_random_episodes(uint32_t seed, unsigned steps, unsigned *episodes, unsigned *quick_stops, unsigned *enabled_passes)
{
    unsigned step;
    bool active_bus = false;
    unsigned y32_open_left = 0u;
    unsigned host_down_left = 0u;
    uint32_t enter_enabled = 0u;

    rng_state = seed;
    start_supervisor_enabled();
    drive_state = 0x0037u;
    wire_seen = 0u;
    for (step = 0u; step < steps; ++step) {
        fake_vt += 50u + rnd(2000u);
        if (rnd(120u) == 0u) {
            active_bus = (rnd(4u) == 0u); /* long stretches of a stuck bus (three in four) and short ones of a bus that works */
        }
        if (sup.state == OAMR_MOTION_DISABLED && rnd(8u) == 0u) {
            sup.state = OAMR_MOTION_ENABLED; /* an enable that was reached (the enable sequence needs the bus, which is mostly stuck here) */
            sup.cause = OAMR_STOP_NONE;
            drive_state = 0x0037u;
            statusword_arrives(drive_state);
        }
        switch (rnd(10u)) {
        case 0:
        case 2:
        case 3: {
            oamr_co_frame_t f = sdo_read((uint8_t)rnd(250u));

            (void)board_can1_send(NULL, &f);
            break;
        }
        case 1:
            statusword_arrives((rnd(3u) != 0u) ? 0x0050u : drive_state);
            break;
        default:
            break;
        }
        if (active_bus || rnd(40u) == 0u) {
            if (fake_bus_start(FAKE_FDCAN1)) {
                fake_bus_finish(FAKE_FDCAN1);
            }
            drive_follows_the_wire();
        }
        if (y32_open_left == 0u && rnd(150u) == 0u) {
            y32_open_left = 3u + rnd(40u);
        }
        if (host_down_left == 0u && rnd(200u) == 0u) {
            host_down_left = 3u + rnd(40u);
        }
        in.y32 = (y32_open_left > 0u) ? OAMR_Y32_STATE_OPEN : OAMR_Y32_STATE_CLOSED;
        in.host_alive = (host_down_left == 0u);
        if (y32_open_left > 0u) {
            y32_open_left--;
        }
        if (host_down_left > 0u) {
            host_down_left--;
        }
        in.enable_edge = (sup.state == OAMR_MOTION_DISABLED) && rnd(6u) == 0u;
        if (sup.state == OAMR_MOTION_ENABLED) {
            enter_enabled++;
        }
        pass();
        if (refused_full() != 0u) {
            CHECK(refused_full() == 0u);
            return;
        }
    }
    *episodes = sup.stop_episode;
    *quick_stops = sup.quick_stops_sent;
    *enabled_passes = enter_enabled;
}

/* Several seeds: one sequence is a probe, the class needs many (the random path depends on every timing of the model). */
static void test_random_episode_changes_escalations_and_retries_never_refuse_a_stop_frame(void)
{
    unsigned seed;
    unsigned episodes_total = 0u;
    unsigned quick_total = 0u;
    unsigned enabled_total = 0u;

    for (seed = 0u; seed < 10u; ++seed) {
        unsigned e = 0u;
        unsigned q = 0u;
        unsigned en = 0u;

        run_random_episodes(99991u + 7919u * seed, 60000u, &e, &q, &en);
        CHECK(refused_full() == 0u);
        episodes_total += e;
        quick_total += q;
        enabled_total += en;
    }
    CHECK(episodes_total >= 150u); /* many episodes happened */
    CHECK(enabled_total > 500u);   /* and the drive was enabled for a good part of the runs */
    CHECK(quick_total > 20u);
}

int main(void)
{
    RUN(test_a_new_episode_finds_room_for_its_disable_with_the_old_stop_frames_still_queued);
    RUN(test_a_new_episode_finds_room_for_its_quick_stop_with_the_old_stop_frames_still_queued);
    RUN(test_no_enable_command_drains_after_the_stop_of_the_new_episode);
    RUN(test_random_episode_changes_escalations_and_retries_never_refuse_a_stop_frame);
    return TEST_END();
}

/* SPDX-License-Identifier: MIT */
/*
 * The order of the stop's transmission and of the drive's answer on ONE timebase (independent firmware audit, 19 Dec round-4 spot-check, finding H2): the board's own CAN files
 * (board_can.c, board_fdcan_rx.c), the real transmit tracker and the real motion supervisor, against a model of the FDCAN controller in which the bus, the receive interrupt and the main loop
 * interleave as the audit describes. A status frame that the controller received BEFORE the stop frame was transmitted must never be dated after it, and so can never confirm the stop.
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

static void statusword_arrives(uint16_t sw, bool raise)
{
    uint8_t d[8] = {0};

    d[0] = (uint8_t)(sw & 0xFFu);
    d[1] = (uint8_t)(sw >> 8);
    fake_rx_arrive(FAKE_FDCAN1, 0x180u + OAMR_ZLAC_NODE_ID, d, 2u, raise);
}

static void start_board(void)
{
    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, T0);
    (void)memset(&can1_stats, 0, sizeof(can1_stats));
    CHECK(board_can1_start());
}

static void drain_rx(void)
{
    oamr_co_frame_t f;
    uint64_t t;

    while (board_can1_pop(&f, &t)) {
    }
}

/* ---- the board's transmit outcome against the receive stamps ---------------------------------------------------------------------------------- */

static uint64_t g_poll_start;

/* The audit's interleaving, between the clock read of the poll and its read of the completion flags: a matching status frame is received and serviced, then the stop frame goes out. */
static void hook_rx_then_wire(void)
{
    fake_vt = g_poll_start + 1u * US;
    statusword_arrives(0x0017u, true); /* serviced at once: stamped +1 */
    fake_vt = g_poll_start + 2u * US;
    fake_bus_finish(FAKE_FDCAN1);      /* the stop frame completes at +2 */
}

static void test_a_status_frame_received_before_the_stop_frame_left_is_not_dated_after_it(void)
{
    oamr_co_frame_t cw = cw_frame(OAMR_CW_QUICK_STOP);
    oamr_co_frame_t rx;
    uint32_t seq = 0u;
    uint64_t bus = 0u;
    uint64_t rx_us = 0u;

    start_board();
    fake_vt = T0;
    CHECK(board_can1_send_ex(&cw, &seq) && seq != 0u);
    CHECK(fake_bus_start(FAKE_FDCAN1));
    g_poll_start = T0 + 10u * US; /* clock to poll +10, matching RX +11, wire TX +12 (the audit's numbers) */
    fake_vt = g_poll_start;
    fake_clock_hook(hook_rx_then_wire);
    CHECK(board_can1_tx_outcome(seq, &bus) == BOARD_CAN1_TX_DONE);
    CHECK(board_can1_pop(&rx, &rx_us));
    CHECK(rx.id == 0x181u);
    CHECK(rx_us <= bus); /* what was received before the transmission is not dated after the time that the transmission is given */
    CHECK(bus >= T0 + 12u * US); /* and that time is not earlier than the transmission */
    drain_rx();
}

/* A status frame that the controller holds when the stop frame completes, its interrupt not yet serviced (latency, a masked section): serviced later it is stamped later. */
static void test_a_status_frame_whose_interrupt_is_late_is_not_dated_after_the_stop_frame(void)
{
    oamr_co_frame_t cw = cw_frame(OAMR_CW_QUICK_STOP);
    oamr_co_frame_t rx;
    uint32_t seq = 0u;
    uint64_t bus = 0u;
    uint64_t rx_us = 0u;

    start_board();
    fake_vt = T0;
    CHECK(board_can1_send_ex(&cw, &seq) && seq != 0u);
    fake_vt = T0 + 500u * US;
    statusword_arrives(0x0017u, false); /* in the controller FIFO, the interrupt is late */
    fake_vt = T0 + 700u * US;
    CHECK(fake_bus_start(FAKE_FDCAN1));
    fake_bus_finish(FAKE_FDCAN1);
    fake_vt = T0 + 1000u * US;
    CHECK(board_can1_tx_outcome(seq, &bus) == BOARD_CAN1_TX_DONE);
    fake_vt = T0 + 5000u * US;
    fake_isr(FAKE_FDCAN1); /* the late interrupt: it stamps the frame now */
    CHECK(board_can1_pop(&rx, &rx_us));
    CHECK(rx_us <= bus);
    drain_rx();
}

/* ---- the whole chain: supervisor, tracker, board ------------------------------------------------------------------------------------------------ */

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

/* One main-loop pass as board_drive.c and board_motion.c do it: the receive queue is drained into the statusword of the pass (its time clamped to the pass), then the supervisor ticks. */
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

    start_board();
    oamr_motion_init(&sup, &cfg, &ops);
    healthy();
    last_req = 0u;
    sup.state = OAMR_MOTION_ENABLED;
    sup.enabled_us = T0;
    sup.cause = OAMR_STOP_NONE;
    shown_sw = 0x0037u; /* operation enabled */
    shown_sw_us = T0 - 5u * MS;
    fake_vt = T0;
    pass();
    CHECK(sup.state == OAMR_MOTION_ENABLED);
}

static void hook_status_then_wire_in_the_poll(void)
{
    fake_vt = g_poll_start + 1u * US;
    statusword_arrives(0x0017u, true);
    fake_vt = g_poll_start + 2u * US;
    fake_bus_finish(FAKE_FDCAN1);
}

static void test_the_audits_interleaving_does_not_confirm_the_stop(void)
{
    start_supervisor_enabled();
    in.host_alive = false; /* a controlled stop: the quick-stop controlword first, the zero target after it */
    fake_vt = T0 + 20u * MS;
    pass();
    CHECK(sup.state == OAMR_MOTION_STOPPING && sup.ev.request != 0u);
    CHECK(fake_bus_start(FAKE_FDCAN1)); /* the quick stop is on the wire */
    in.host_alive = true;
    /* The pass that polls the controller: the clock is read, the drive's matching status frame is received and serviced, then the stop frame completes, then the flags are read. */
    fake_vt = T0 + 40u * MS;
    g_poll_start = fake_vt;
    fake_clock_hook(hook_status_then_wire_in_the_poll);
    pass();
    fake_vt = T0 + 60u * MS;
    pass(); /* the next pass sees the status frame that was received before the stop frame left */
    CHECK(sup.confirm_us == 0u); /* it is not the drive's answer to the stop: the order is not established */
    CHECK(sup.disable_confirm_us == 0u);
    drain_rx();
}

static void test_a_status_frame_that_comes_after_the_transmission_confirms_the_stop(void)
{
    start_supervisor_enabled();
    in.host_alive = false;
    fake_vt = T0 + 20u * MS;
    pass();
    CHECK(sup.state == OAMR_MOTION_STOPPING && sup.ev.request != 0u);
    CHECK(fake_bus_start(FAKE_FDCAN1));
    fake_bus_finish(FAKE_FDCAN1);
    in.host_alive = true;
    fake_vt = T0 + 40u * MS;
    pass(); /* the poll sees the transmission */
    CHECK(sup.stop_tx_us != 0u);
    fake_vt = T0 + 50u * MS;
    statusword_arrives(0x0017u, true); /* the drive answers after the transmission */
    fake_vt = T0 + 60u * MS;
    pass();
    CHECK(sup.confirm_us == T0 + 50u * MS);
    CHECK(sup.confirm_us > sup.stop_tx_us);
    drain_rx();
}

/* ---- after the fix: the positive control and the dating of the enqueue ------------------------------------------------------------------------- */

static void test_a_status_frame_after_the_audits_interleaving_confirms_the_stop(void)
{
    start_supervisor_enabled();
    in.host_alive = false;
    fake_vt = T0 + 20u * MS;
    pass();
    CHECK(sup.state == OAMR_MOTION_STOPPING && sup.ev.request != 0u);
    CHECK(fake_bus_start(FAKE_FDCAN1));
    in.host_alive = true;
    fake_vt = T0 + 40u * MS;
    g_poll_start = fake_vt;
    fake_clock_hook(hook_status_then_wire_in_the_poll);
    pass();
    fake_vt = T0 + 60u * MS;
    pass();
    CHECK(sup.confirm_us == 0u); /* the frame received before the stop frame left: not the answer */
    CHECK(sup.stop_tx_us >= T0 + 40u * MS + 2u * US); /* the time of the transmission is not earlier than the transmission */
    fake_vt = T0 + 80u * MS;
    statusword_arrives(0x0017u, true); /* the drive's status frame after the stop frame */
    fake_vt = T0 + 90u * MS;
    pass();
    CHECK(sup.confirm_us == T0 + 80u * MS); /* it is the answer, at its own time */
    CHECK(sup.confirm_us > sup.stop_tx_us);
    drain_rx();
}

static uint64_t ops_accept(void *ctx)
{
    (void)ctx;
    return board_can1_last_accept_us();
}

static void hook_the_add_takes_time(void)
{
    fake_vt += 30u * US; /* between the clock read at the start of the send and the end of the add */
}

static void test_the_enqueue_of_a_stop_frame_is_the_acceptance_boundary_not_the_time_of_the_pass(void)
{
    start_supervisor_enabled();
    oamr_motion_set_accept_clock(&sup, ops_accept);
    in.host_alive = false;
    fake_vt = T0 + 20u * MS;
    fake_clock_hook(hook_the_add_takes_time);
    pass();
    CHECK(sup.state == OAMR_MOTION_STOPPING);
    CHECK(sup.first_frame_us >= T0 + 20u * MS + 30u * US); /* the frame was accepted 30 us after the pass began: that is the enqueue */
    CHECK(sup.stop_cw_us == sup.first_frame_us);
    drain_rx();
}

/* ---- the record pairs the request of a stop frame with the transmission of THAT frame -------------------------------------------------------- */

static uint64_t rec64(unsigned lo)
{
    return (uint64_t)board_can_tx_record[lo] | ((uint64_t)board_can_tx_record[lo + 1u] << 32);
}

static void test_the_stop_zero_has_its_own_identity_in_the_record(void)
{
    oamr_co_frame_t cw = cw_frame(OAMR_CW_QUICK_STOP);
    oamr_co_frame_t zero = zero_frame();
    uint32_t seq = 0u;
    uint64_t bus = 0u;

    start_board();
    fake_vt = T0;
    CHECK(board_can1_send_ex(&cw, &seq));
    CHECK(fake_bus_start(FAKE_FDCAN1));
    fake_bus_finish(FAKE_FDCAN1);
    fake_vt = T0 + 1000u * US;
    CHECK(board_can1_tx_outcome(seq, &bus) == BOARD_CAN1_TX_DONE);
    board_can1_poll_state();
    CHECK(rec64(BOARD_CAN_TX_REC_LAST_STOP_BUS_US_LO) != 0u); /* the quick stop went out */
    /* The supervisor's zero target goes through board_can1_send, which passes no identity: the record must still follow THIS frame. */
    fake_vt = T0 + 2000u * US;
    board_can1_mark_stop_zero(true);
    CHECK(board_can1_send(NULL, &zero));
    board_can1_mark_stop_zero(false);
    CHECK(rec64(BOARD_CAN_TX_REC_LAST_STOP_REQUEST_US_LO) >= T0 + 2000u * US);
    CHECK(rec64(BOARD_CAN_TX_REC_LAST_STOP_BUS_US_LO) == 0u); /* the zero has not gone out: the bus time of the quick stop is not its */
    CHECK(fake_bus_start(FAKE_FDCAN1));
    fake_bus_finish(FAKE_FDCAN1);
    fake_vt = T0 + 3000u * US;
    board_can1_poll_state();
    CHECK(rec64(BOARD_CAN_TX_REC_LAST_STOP_BUS_US_LO) >= T0 + 3000u * US); /* now it is the zero's own */
}

int main(void)
{
    RUN(test_a_status_frame_received_before_the_stop_frame_left_is_not_dated_after_it);
    RUN(test_a_status_frame_whose_interrupt_is_late_is_not_dated_after_the_stop_frame);
    RUN(test_the_audits_interleaving_does_not_confirm_the_stop);
    RUN(test_a_status_frame_that_comes_after_the_transmission_confirms_the_stop);
    RUN(test_a_status_frame_after_the_audits_interleaving_confirms_the_stop);
    RUN(test_the_enqueue_of_a_stop_frame_is_the_acceptance_boundary_not_the_time_of_the_pass);
    RUN(test_the_stop_zero_has_its_own_identity_in_the_record);
    return TEST_END();
}

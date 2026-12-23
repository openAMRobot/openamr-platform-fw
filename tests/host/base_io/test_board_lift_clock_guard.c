/* SPDX-License-Identifier: MIT */
/*
 * The inner time guard of board_lift_poll() (App/Src/board_lift.c), the real file compiled for the host (independent firmware audit, 19 Dec round-4 spot-check: "the inner
 * guard is not directly host-tested"). board_loop.c calls the lift poll only on a pass whose time is valid (tests/host/base_io/test_board_loop_clock.c checks THAT with a stub);
 * this checks the guard inside the poll itself, so that it holds for any other caller: on a pass whose time is not valid the poll consumes nothing and sends nothing (no frame
 * is read, no heartbeat, no NMT start, no permit frame, no retry), and nothing is counted. It does not recall a frame that the controller has already accepted.
 */
#include "test_harness.h"

#include "board_base_status.h"
#include "board_bms.h"
#include "board_can3.h"
#include "board_clock.h"
#include "board_drive.h"
#include "board_io.h"
#include "board_lift.h"
#include "board_loop.h"
#include "board_motion.h"

#include <string.h>

#define MS(x) ((uint64_t)(x) * 1000u)

/* ---- the stand-ins of everything the lift module reads or writes on the board ---- */
board_can_stats_t can3_stats;
board_drive_record_t board_drive_record;

static bool time_valid;
static unsigned start_calls;
static unsigned poll_state_calls;
static unsigned pop_calls;
static unsigned send_calls;
static unsigned status_calls;
static bool rx_waiting;
static oamr_can_tx_t tracker;
static oamr_base_obs_t obs;

bool board_loop_time_valid(void)
{
    return time_valid;
}

oamr_tick_status_t board_clock_now_us(uint64_t *now_us)
{
    *now_us = 0u;
    return OAMR_TICK_OK;
}

uint32_t board_base_boot_id(void)
{
    return 0x1234ABCDu;
}

bool board_base_stopped(void)
{
    return true;
}

bool board_base_stopped_below(void)
{
    return true;
}

bool board_bms_motion_inhibit(void)
{
    return false;
}

board_y32_contacts_t board_io_y32_contacts(void)
{
    return BOARD_Y32_CLOSED;
}

bool board_drive_wheel_feedback(uint64_t now_us, oamr_drive_wheel_feedback_t *left, oamr_drive_wheel_feedback_t *right)
{
    (void)now_us;
    (void)left;
    (void)right;
    return false;
}

const oamr_base_obs_t *board_motion_obs(void)
{
    return &obs;
}

void board_motion_lift_view(uint64_t now_us, uint64_t max_age_us, board_motion_lift_view_t *out)
{
    (void)now_us;
    (void)max_age_us;
    memset(out, 0, sizeof(*out));
    out->valid = true;
    out->host_alive = true;
}

bool board_can3_start(void)
{
    start_calls++;
    can3_stats.started = 1u;
    return true;
}

void board_can3_poll_state(void)
{
    poll_state_calls++;
}

bool board_can3_pop(oamr_co_frame_t *frame, uint64_t *rx_us)
{
    pop_calls++;
    if (!rx_waiting) {
        return false;
    }
    rx_waiting = false;
    memset(frame, 0, sizeof(*frame));
    frame->id = 0x710u; /* a heartbeat of the lift node */
    frame->dlc = 1u;
    frame->data[0] = 0x05u;
    *rx_us = 0u;
    return true;
}

bool board_can3_send_class(void *ctx, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint64_t now_us, uint32_t *token)
{
    (void)ctx;
    (void)frame;
    (void)cls;
    (void)now_us;
    send_calls++;
    if (token != NULL) {
        *token = send_calls;
    }
    return true;
}

oamr_lift_tx_status_t board_can3_tx_status(void *ctx, uint32_t token, uint64_t now_us)
{
    (void)ctx;
    (void)token;
    (void)now_us;
    status_calls++;
    return OAMR_LIFT_TX_TRANSMITTED;
}

const oamr_can_tx_t *board_can3_tx(void)
{
    return &tracker;
}

static void start(void)
{
    memset(&board_lift_record, 0, sizeof(board_lift_record));
    memset(&can3_stats, 0, sizeof(can3_stats));
    memset(&obs, 0, sizeof(obs));
    memset(&tracker, 0, sizeof(tracker));
    start_calls = 0u;
    poll_state_calls = 0u;
    pop_calls = 0u;
    send_calls = 0u;
    status_calls = 0u;
    rx_waiting = false;
    time_valid = true;
    board_lift_init();
}

static void test_a_pass_whose_time_is_not_valid_consumes_and_sends_nothing(void)
{
    unsigned i;

    start();
    CHECK(board_lift_record.can_started == 1u);
    time_valid = false;
    rx_waiting = true; /* a frame is waiting in the receive queue */
    for (i = 0u; i < 1000u; i++) {
        board_lift_poll(MS(100) + (uint64_t)i * MS(1), true);
    }
    CHECK(send_calls == 0u);                 /* no heartbeat, no NMT start, no permit frame, no retry */
    CHECK(pop_calls == 0u && rx_waiting);    /* the receive queue is not read either: nothing is consumed on a time that cannot be trusted */
    CHECK(poll_state_calls == 0u);
    CHECK(board_lift_record.polls == 0u);    /* and nothing is counted: the pass did not happen */
    CHECK(status_calls == 0u);
}

static void test_a_pass_whose_time_is_valid_runs_the_link(void)
{
    start();
    time_valid = true;
    board_lift_poll(MS(100), true);
    CHECK(send_calls >= 1u);                 /* the boot-up heartbeat, at least */
    CHECK(poll_state_calls == 1u && pop_calls >= 1u);
    CHECK(board_lift_record.polls == 1u);
}

static void test_the_poll_goes_on_where_it_stopped_when_the_time_is_valid_again_and_does_not_burst(void)
{
    unsigned i;
    unsigned before;

    start();
    time_valid = true;
    board_lift_poll(MS(100), true);
    before = send_calls;
    time_valid = false;
    for (i = 0u; i < 500u; i++) {
        board_lift_poll(MS(101) + (uint64_t)i * MS(1), true);
    }
    CHECK(send_calls == before);             /* silent for the whole time that was not valid (CTL-017's own stale rule withdraws the permit) */
    time_valid = true;
    board_lift_poll(MS(700), true);
    CHECK(send_calls - before <= 3u);        /* a heartbeat and a permit frame at most: no burst of the frames that were due meanwhile */
    CHECK(board_lift_record.polls == 2u);
}

int main(void)
{
    RUN(test_a_pass_whose_time_is_not_valid_consumes_and_sends_nothing);
    RUN(test_a_pass_whose_time_is_valid_runs_the_link);
    RUN(test_the_poll_goes_on_where_it_stopped_when_the_time_is_valid_again_and_does_not_burst);
    return TEST_END();
}

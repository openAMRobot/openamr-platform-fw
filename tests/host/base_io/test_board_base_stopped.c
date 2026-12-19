/* SPDX-License-Identifier: MIT */
/*
 * board_base_stopped_below() of App/Src/board_base_status.c, the real file compiled for the host (independent firmware audit, 19 Dec spot-check, C17 merge detail).
 * The accessor is the "wheels are below the limit, the hold is still running" evidence of the lift permit. It must be the stopped rule's own flag (qualifying), not the
 * value of the hold's start time: a hold that starts at time zero has a start time of 0, and the permit must still see NOT_QUALIFIED there, not MOVING.
 */
#include "test_harness.h"

#include "board_base_status.h"
#include "board_boot.h"
#include "board_lift.h"
#include "board_motion.h"
#include "oamr/lift_permit.h"

#include <string.h>

#define MS(x) ((uint64_t)(x) * 1000u)

volatile board_reset_log_t board_reset_log;
uint32_t oamr_host_uid[3] = {1u, 2u, 3u};

static oamr_base_obs_t obs;
static oamr_reset_record_t reset_record;

const oamr_base_obs_t *board_motion_obs(void)
{
    return &obs;
}

const oamr_reset_record_t *board_boot_reset_record(void)
{
    return &reset_record;
}

bool board_lift_aux(oamr_lift_aux_t *out)
{
    (void)out;
    return false;
}

uint32_t board_clock_epoch(void)
{
    return 0u;
}

static void start(void)
{
    memset(&obs, 0, sizeof(obs));
    obs.feedback_valid = true;
    obs.left_rpm = 0.0f;
    obs.right_rpm = 0.0f;
    board_base_status_init(0u);
}

/* The hold starts at time ZERO: the accessor says "below the limit" (and the base is not stopped yet), so the permit's stop evidence is NOT_QUALIFIED, not MOVING. */
static void test_a_hold_that_starts_at_time_zero_is_qualifying_and_not_moving(void)
{
    start();
    board_base_status_poll(0u);
    CHECK(board_base_stopped_below());
    CHECK(!board_base_stopped());
    CHECK(oamr_lift_stop_evidence(true, board_base_stopped_below(), board_base_stopped()) == OAMR_STOP_EVIDENCE_NOT_QUALIFIED);
    board_base_status_poll(MS(100));
    CHECK(board_base_stopped_below() && !board_base_stopped());
    board_base_status_poll(MS(500)); /* the hold (500 ms in this build's setting) is done: stopped */
    CHECK(board_base_stopped());
    CHECK(oamr_lift_stop_evidence(true, board_base_stopped_below(), board_base_stopped()) == OAMR_STOP_EVIDENCE_STOPPED);
}

static void test_a_moving_base_is_not_below_and_invalid_feedback_is_unknown(void)
{
    start();
    obs.left_rpm = 5.0f;
    board_base_status_poll(MS(10));
    CHECK(!board_base_stopped_below() && !board_base_stopped());
    CHECK(oamr_lift_stop_evidence(true, board_base_stopped_below(), board_base_stopped()) == OAMR_STOP_EVIDENCE_MOVING);
    obs.left_rpm = 0.0f;
    obs.feedback_valid = false;
    board_base_status_poll(MS(20));
    CHECK(!board_base_stopped_below());
    CHECK(oamr_lift_stop_evidence(false, board_base_stopped_below(), board_base_stopped()) == OAMR_STOP_EVIDENCE_UNKNOWN);
}

int main(void)
{
    RUN(test_a_hold_that_starts_at_time_zero_is_qualifying_and_not_moving);
    RUN(test_a_moving_base_is_not_below_and_invalid_feedback_is_unknown);
    return TEST_END();
}

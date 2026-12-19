/* SPDX-License-Identifier: MIT */
/*
 * The start of FDCAN1 and FDCAN2 (independent firmware audit, 19 Dec round-4 spot-check, question 4): the shared receive pop helper is qualified for the receive FIFO in BLOCKING mode only
 * (the overwrite branch is dormant), so the start checks the mode before it enables the notification or starts the controller, and a start that cannot qualify returns false (the drive path
 * and the BMS path report that as their start fault).
 */
#include "test_harness.h"

#include "board_can.h"
#include "board_can2.h"
#include "fake_fdcan.h"
#include "oamr_drive_config.h"

#include <string.h>

static void test_fdcan1_starts_with_the_receive_fifo_in_blocking_mode(void)
{
    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, 1000u);
    (void)memset(&can1_stats, 0, sizeof(can1_stats));
    CHECK(board_can1_start());
    CHECK(can1_stats.started == 1u);
    CHECK(fake_calls[FAKE_FDCAN1].activate_notification == 1u && fake_calls[FAKE_FDCAN1].start == 1u);
}

static void test_fdcan1_refuses_to_start_with_the_receive_fifo_in_overwrite_mode(void)
{
    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, 1000u);
    (void)memset(&can1_stats, 0, sizeof(can1_stats));
    fake_set_rx_fifo_mode(FAKE_FDCAN1, FDCAN_RX_FIFO_OVERWRITE);
    CHECK(!board_can1_start());
    CHECK(can1_stats.started == 0u);
    CHECK(fake_calls[FAKE_FDCAN1].activate_notification == 0u); /* checked before the notification and the start */
    CHECK(fake_calls[FAKE_FDCAN1].start == 0u);
}

static void test_fdcan2_starts_with_the_receive_fifo_in_blocking_mode(void)
{
    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, 1000u);
    (void)memset(&can2_stats, 0, sizeof(can2_stats));
    CHECK(board_can2_start());
    CHECK(can2_stats.started == 1u);
    CHECK(fake_calls[FAKE_FDCAN2].activate_notification == 1u && fake_calls[FAKE_FDCAN2].start == 1u);
}

static void test_fdcan2_refuses_to_start_with_the_receive_fifo_in_overwrite_mode(void)
{
    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, 1000u);
    (void)memset(&can2_stats, 0, sizeof(can2_stats));
    fake_set_rx_fifo_mode(FAKE_FDCAN2, FDCAN_RX_FIFO_OVERWRITE);
    CHECK(!board_can2_start());
    CHECK(can2_stats.started == 0u);
    CHECK(fake_calls[FAKE_FDCAN2].activate_notification == 0u);
    CHECK(fake_calls[FAKE_FDCAN2].start == 0u);
}

static void test_the_overwrite_mode_of_one_controller_does_not_stop_the_other(void)
{
    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, 1000u);
    (void)memset(&can1_stats, 0, sizeof(can1_stats));
    (void)memset(&can2_stats, 0, sizeof(can2_stats));
    fake_set_rx_fifo_mode(FAKE_FDCAN2, FDCAN_RX_FIFO_OVERWRITE);
    CHECK(board_can1_start());
    CHECK(!board_can2_start());
}

int main(void)
{
    RUN(test_fdcan1_starts_with_the_receive_fifo_in_blocking_mode);
    RUN(test_fdcan1_refuses_to_start_with_the_receive_fifo_in_overwrite_mode);
    RUN(test_fdcan2_starts_with_the_receive_fifo_in_blocking_mode);
    RUN(test_fdcan2_refuses_to_start_with_the_receive_fifo_in_overwrite_mode);
    RUN(test_the_overwrite_mode_of_one_controller_does_not_stop_the_other);
    return TEST_END();
}

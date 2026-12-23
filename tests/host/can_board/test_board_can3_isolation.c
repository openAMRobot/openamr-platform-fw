/* SPDX-License-Identifier: MIT */
/*
 * The lift bus (FDCAN3, lane H) is not touched by what round 5 added to the CAN1 file: the masked drain with the transmit fence after a completion, the 8-element transmit FIFO with its reserved
 * stops, and the receive-mode check at start. The one strong receive callback of the HAL is in board_can.c, so the events of FDCAN3 pass through it: they go to the handler of the lift bus and to
 * nothing of CAN1, and the events of FDCAN1 never reach the handler of the lift bus.
 */
#include "test_harness.h"

#include "board_can.h"
#include "fake_fdcan.h"
#include "fake_lift_bus.h"
#include "oamr_drive_config.h"

#include <string.h>

static void test_an_event_of_fdcan3_goes_to_the_lift_handler_and_not_to_the_can1_drain(void)
{
    const uint8_t data[8] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u};
    const uint32_t frames_before = can1_stats.rx_frames;

    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, 1000u);
    fake_lift_reset();
    (void)memset(&can1_stats, 0, sizeof(can1_stats));
    fake_rx_arrive(FAKE_FDCAN1, 0x181u, data, 8u, false); /* a CAN1 frame is waiting in its FIFO, its interrupt delayed */
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    CHECK(fake_lift_rx_calls() == 1u);
    CHECK(fake_lift_rx_last_handle() == (void *)&hfdcan3 && fake_lift_rx_last_its() == FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    CHECK(can1_stats.rx_frames == frames_before);  /* the CAN1 drain did not run for the lift bus */
    CHECK(fake_rx_fill(FAKE_FDCAN1) == 1u);        /* and the CAN1 frame is still in its FIFO */
}

static void test_an_event_of_fdcan1_never_reaches_the_lift_handler(void)
{
    const uint8_t data[8] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u};

    fake_reset(OAMR_CAN1_TX_FIFO_ELEMENTS, 1000u);
    fake_lift_reset();
    (void)memset(&can1_stats, 0, sizeof(can1_stats));
    fake_rx_arrive(FAKE_FDCAN1, 0x181u, data, 8u, false);
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    CHECK(fake_lift_rx_calls() == 0u);
    CHECK(can1_stats.rx_frames == 1u && fake_rx_fill(FAKE_FDCAN1) == 0u);
}

int main(void)
{
    RUN(test_an_event_of_fdcan3_goes_to_the_lift_handler_and_not_to_the_can1_drain);
    RUN(test_an_event_of_fdcan1_never_reaches_the_lift_handler);
    return TEST_END();
}

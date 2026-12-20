/* SPDX-License-Identifier: MIT */
/*
 * The lift bus (FDCAN3, lane H) as the CAN1 file sees it: board_can.c holds the one strong HAL_FDCAN_RxFifo0Callback and hands the events of FDCAN3 to board_can3_rx_fifo0() (board_can3.c).
 * This project models FDCAN1 and FDCAN2 only: here is the handle of FDCAN3 and a counting stand-in of that handler, so that the dispatch can be tested and nothing else of the lift bus is built.
 */
#include "stm32h7xx_hal.h"

#include "fake_lift_bus.h"

FDCAN_HandleTypeDef hfdcan3;

static unsigned calls;
static void *last_handle;
static uint32_t last_its;

void board_can3_rx_fifo0(void *hfdcan, uint32_t rx_fifo0_its)
{
    calls++;
    last_handle = hfdcan;
    last_its = rx_fifo0_its;
}

unsigned fake_lift_rx_calls(void)
{
    return calls;
}

void *fake_lift_rx_last_handle(void)
{
    return last_handle;
}

uint32_t fake_lift_rx_last_its(void)
{
    return last_its;
}

void fake_lift_reset(void)
{
    calls = 0u;
    last_handle = 0;
    last_its = 0u;
}

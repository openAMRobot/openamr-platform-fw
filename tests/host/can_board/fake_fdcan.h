/* SPDX-License-Identifier: MIT */
#ifndef OAMR_FAKE_FDCAN_H
#define OAMR_FAKE_FDCAN_H

/*
 * A model of the two FDCAN controllers that the board's CAN files drive (FDCAN1: the ZLAC bus, FDCAN2: the BMS bus), behind the registers and the HAL calls that those files use:
 * a transmit FIFO in strict order with TXBRP, TXBTO and TXBCF, a bus that completes a frame only when the test lets it, a receive FIFO 0 with RXF0C/RXF0S in blocking or overwrite mode,
 * the interrupt mask (PRIMASK) with an interrupt that is held pending while it is set, and a virtual clock that can run a hook right after it has been read. The test composes
 * the interleavings of the bus, the interrupt and the main loop that the independent firmware audit (19 Dec round-4 spot-check) describes.
 */

#include "stm32h7xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#define FAKE_FDCAN1 0
#define FAKE_FDCAN2 1

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

/* The virtual clock (microseconds) that board_clock_now_us() returns. A hook runs once, right AFTER the next read of the clock has taken its value. */
extern uint64_t fake_vt;
typedef void (*fake_hook_t)(void);
void fake_clock_hook(fake_hook_t hook);

/* Back to power-on: both controllers stopped and empty, the clock at start_us, no hook, the interrupt mask clear. tx_depth1 is the number of transmit FIFO elements of FDCAN1. */
void fake_reset(uint32_t tx_depth1, uint64_t start_us);

/* The bus: take the oldest requested element onto the wire (false when there is none or one is on the wire already), and complete the one on the wire. */
bool fake_bus_start(int ctl);
void fake_bus_finish(int ctl);
unsigned fake_wire_count(int ctl);
uint32_t fake_wire_id(int ctl, unsigned n);
const uint8_t *fake_wire_data(int ctl, unsigned n);

/* A frame arrives from the bus into receive FIFO 0 (a classic standard frame). raise: the controller raises the new-message interrupt; it runs now unless the interrupts are masked
 * (then it runs when they are unmasked); raise false = the interrupt is delayed and the test runs it with fake_isr(). A full FIFO in blocking mode loses the frame. */
void fake_rx_arrive(int ctl, uint32_t id, const uint8_t data[8], uint8_t dlc, bool raise);
void fake_isr(int ctl);
unsigned fake_rx_fill(int ctl);
unsigned fake_rx_lost(int ctl);
void fake_set_rx_fifo_mode(int ctl, uint32_t mode); /* FDCAN_RX_FIFO_BLOCKING or FDCAN_RX_FIFO_OVERWRITE */

/* What the firmware asked of the controller, in order. */
typedef struct {
    unsigned config_filter;
    unsigned config_global;
    unsigned activate_notification;
    unsigned start;
} fake_calls_t;
extern fake_calls_t fake_calls[2];
void fake_fail_start(int ctl, bool fail); /* HAL_FDCAN_Start returns HAL_ERROR */

#endif

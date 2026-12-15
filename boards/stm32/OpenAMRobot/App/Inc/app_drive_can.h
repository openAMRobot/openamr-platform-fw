/* SPDX-License-Identifier: MIT */
#ifndef APP_DRIVE_CAN_H
#define APP_DRIVE_CAN_H

/*
 * CAN1 glue for the drive backend. Receive goes through Evans's
 * fdcan_adapter_receive(FDCAN_ADAPTER_FDCAN1); fdcan_adapter.c has no CAN1
 * transmit, so transmit is here and refuses unless FDCAN1 is configured in
 * normal mode with a TX FIFO (the current .ioc has bus monitoring and a TX
 * FIFO of 0 elements: every send is refused and counted).
 */

#include "oamr/co_frame.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* oamr_co_send_fn for the backend. ctx unused. */
bool app_drive_can_send(void *ctx, const oamr_co_frame_t *frame);

/* Next received CAN1 standard frame; false when the queue is empty. */
bool app_drive_can_receive(oamr_co_frame_t *frame);

/* FDCAN1 bus-off as seen by the adapter. */
bool app_drive_can_bus_off(void);

bool app_drive_can_tx_possible(void);
uint32_t app_drive_can_tx_blocked(void);
uint32_t app_drive_can_tx_errors(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_DRIVE_CAN_H */

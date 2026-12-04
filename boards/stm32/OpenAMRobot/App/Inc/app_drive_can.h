/* SPDX-License-Identifier: MIT */
#ifndef APP_DRIVE_CAN_H
#define APP_DRIVE_CAN_H

/*
 * CAN1 glue for the drive backend.
 *
 * Receive goes through fdcan_adapter_receive(FDCAN_ADAPTER_FDCAN1).
 * Transmit: app_drive_can_send() puts the frame on a bounded TX queue
 * (oamr/can_tx_queue.h, 16 frames); app_drive_can_flush() hands queued frames
 * to the output adapter while it reports free slots. A full queue refuses
 * the frame and counts it. While FDCAN1 is bus-off every queued frame is
 * dropped and counted (no stale command after recovery).
 *
 * Output adapter, chosen at build time:
 *   - default: fdcan_adapter_send_drive_frame() on FDCAN1 (normal mode, TX
 *     FIFO; refused and counted otherwise);
 *   - OAMR_DRIVE_CAN_NO_OUTPUT=1: no-output adapter. Nothing reaches FDCAN1;
 *     every frame that would be sent is recorded in a ring
 *     (app_drive_can_record()) for host tests, Renode runs and the bench
 *     "listen first" step.
 */

#include "oamr/can_tx_queue.h"
#include "oamr/co_frame.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void app_drive_can_init(void);

/* oamr_co_send_fn for the backend. ctx unused. Queues the frame. */
bool app_drive_can_send(void *ctx, const oamr_co_frame_t *frame);

/* Submit queued frames to the output adapter (call once per main loop). */
void app_drive_can_flush(void);

/* Next received CAN1 standard frame; false when the queue is empty. */
bool app_drive_can_receive(oamr_co_frame_t *frame);

/* FDCAN1 bus-off as seen by the adapter. */
bool app_drive_can_bus_off(void);

bool app_drive_can_tx_possible(void);
bool app_drive_can_no_output(void);
uint32_t app_drive_can_tx_blocked(void);
uint32_t app_drive_can_tx_errors(void);
const oamr_can_tx_counters_t *app_drive_can_tx_counters(void);
const oamr_can_tx_record_t *app_drive_can_record(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_DRIVE_CAN_H */

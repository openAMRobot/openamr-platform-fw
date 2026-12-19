/* SPDX-License-Identifier: MIT */
#ifndef BOARD_DRIVE_CFG_H
#define BOARD_DRIVE_CFG_H

#include "board_drive.h"
#include "oamr/co_frame.h"
#include "oamr/zlac_backend.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The board's configuration of the ZLAC backend (portable: no HAL, host-tested), built from Config/oamr_drive_config.h:
 * the board entries that the pinned table (decision D-24, platform-fw #68) does not hold or that are ruled, the timing, the
 * options (configure_drive and start_drive_nmt on: the drive is written to RAM and read back, then started, never enabled),
 * and the frame guard of the send path.
 */

/* The board's pinned entries, for oamr_zlac_config_t.extra_pins. */
const oamr_zlac_pin_t *board_drive_extra_pins(uint8_t *count);

/* Fill a backend configuration. The hooks are the board's (CAN1 send, a clock sample, a transmit-ready test). */
void board_drive_cfg_fill(oamr_zlac_config_t *cfg, oamr_co_send_fn send, void *send_ctx, uint64_t (*submission_us)(void *ctx),
                          bool (*ordered_tx_ready)(void *ctx));

/*
 * What this step lets onto CAN1 (the frame guard, applied by the board before the controller sees a frame):
 *   - NMT start remote node and enter pre-operational for the drive node only (000h, 2 bytes);
 *   - SDO requests to the drive node (600h + node, 8 bytes): every upload, and an expedited download only to an entry of
 *     the pinned table that has an owner value (write = true);
 * and the velocity RPDO (0x300 + node, 8 bytes): all targets zero always, any other value only while the supervisor has granted motion
 * (targets_permitted). Nothing else: never the store object 2010h (the drive's non-volatile memory), never the controlword 6040h from this
 * path (the supervisor has its own, see below), never 60FFh by SDO, SYNC or any other NMT command, never an extended or longer frame.
 */
typedef enum {
  BOARD_DRIVE_FRAME_ALLOWED = 0,
  BOARD_DRIVE_FRAME_BLOCKED = 1,
  BOARD_DRIVE_FRAME_BLOCKED_STORE_2010H = 2,
  BOARD_DRIVE_FRAME_BLOCKED_CONTROLWORD = 3
} board_drive_frame_class_t;

board_drive_frame_class_t board_drive_frame_class(const oamr_co_frame_t *frame, const oamr_zlac_pin_t *pins, uint8_t n_pins,
                                                  uint8_t node, bool targets_permitted);

/*
 * The controlword is not the backend's: the motion supervisor writes it (6040h, SDO download of two bytes) and only these six values go out
 * (CiA 402: 0x0000 disable voltage, 0x0002 quick stop, 0x0006 shutdown, 0x0007 switch on, 0x000F enable operation, 0x0080 fault reset). Quick stop and the fault
 * reset were added on 18 Dec (owner's decisions: controlled causes stop with a quick stop; a drive fault is reset by its own request, never by an enable).
 * The guard above still refuses every 6040h from any other path.
 */
bool board_drive_controlword_allowed(uint16_t controlword);
bool board_drive_controlword_frame(oamr_co_frame_t *frame, uint8_t node, uint16_t controlword);

/*
 * The named fault of the drive path now (BOARD_DRIVE_FAULT_NONE when there is none), from the backend and the board's own
 * counters: a configuration step that failed (by its reason), bus-off, a frame the guard refused, a full read-back cycle in
 * which an object was aborted (the abort code is in the pin report) or not answered, a drive that restarted after it had been
 * configured, a lost heartbeat. A lost heartbeat is a fault only once the drive has been configured (configured_once): before
 * that the drive's heartbeat period is still its power-up value (1017h is written by the sequence), and an unanswered drive
 * is named by its unanswered requests.
 * *first_index and *first_sub name the object concerned (0 when none). Portable, host-tested.
 */
board_drive_fault_t board_drive_classify_fault(const oamr_zlac_backend_t *backend, bool configured_once, bool bus_off,
                                               uint32_t tx_blocked, uint16_t *first_index, uint8_t *first_sub,
                                               uint32_t *abort_code);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_DRIVE_CFG_H */

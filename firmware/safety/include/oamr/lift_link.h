/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_LINK_H
#define OAMR_LIFT_LINK_H
/*
 * Base side of the lift command path on FDCAN3 to CTL-017 (node 0x10).
 *
 * LANE H DRAFT. Needs two human approvals, one of them Evans; not to be
 * flashed before approval. The hardwired E-stop removes lift motor power
 * independently of CAN3; nothing here replaces it.
 *
 * Wire format: the #15 proposal as implemented by tools/can_sil/ctl017_emulator.py
 * (pending Evans): RPDO1 0x210 {seq, op, stop_id}, TPDO1 0x190 {state, flags,
 * position u16, active_stop_id, last_seq, cmd_result, status_counter}, NMT
 * start, core heartbeat 0x701. op: 0 STOP, 1 MOVE_TO_STOP, 2 CLEAR_FAULT,
 * 3 START_HOMING.
 *
 * Rules:
 *   - STOP is always sent, never gated.
 *   - MOVE_TO_STOP and START_HOMING are sent only while the base permit
 *     (base_permit.h) is true; otherwise rejected locally (LIFT_REJ_PERMIT).
 *   - While a move or homing is active the command is repeated every
 *     keepalive_us (the node's RPDO1 keep-alive, D12 alternative a), and only
 *     while the permit stays true. When the permit drops, STOP is sent once at
 *     once and the keep-alive stops, so the node also stops on its own
 *     keep-alive timeout (F07) if the STOP frame is lost.
 *   - Lift status is known only while TPDO1 is fresh (status_stale_us);
 *     unknown is reported as such (lift_known false) and blocks base motion
 *     when lift_blocks_base is set in base_safety.
 *   - CLEAR_FAULT is sent only with the base stopped (base_stopped true).
 * The lift permit (the base's evidence) is not transmitted on CAN3 in the
 * #15 proposal; the base gates its own commands. A transmitted permit object
 * is open (CONFLICT, see docs/safety/base-safety-path.md).
 *
 * Pure C11, no HAL.
 */
#include "oamr/co_frame.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_LIFT_NODE_ID 0x10u
#define OAMR_LIFT_RPDO1 (0x200u + OAMR_LIFT_NODE_ID)
#define OAMR_LIFT_TPDO1 (0x180u + OAMR_LIFT_NODE_ID)

typedef enum {
    OAMR_LIFT_OP_STOP = 0,
    OAMR_LIFT_OP_MOVE_TO_STOP = 1,
    OAMR_LIFT_OP_CLEAR_FAULT = 2,
    OAMR_LIFT_OP_START_HOMING = 3
} oamr_lift_op_t;

/* Lift node states as reported in TPDO1 byte 0 (#15 proposal). */
typedef enum {
    OAMR_LIFT_ST_INIT = 0,
    OAMR_LIFT_ST_UNHOMED,
    OAMR_LIFT_ST_HOMING,
    OAMR_LIFT_ST_IDLE,
    OAMR_LIFT_ST_MOVING,
    OAMR_LIFT_ST_STOPPING,
    OAMR_LIFT_ST_FAULT
} oamr_lift_state_t;

typedef enum {
    OAMR_LIFT_OK = 0,
    OAMR_LIFT_REJ_PERMIT,      /* base permit false */
    OAMR_LIFT_REJ_NOT_STOPPED, /* CLEAR_FAULT with the base moving */
    OAMR_LIFT_REJ_ARG,         /* bad op or stop id */
    OAMR_LIFT_REJ_TX,          /* transmit failed */
    OAMR_LIFT_REJ_CONFIG       /* not configured */
} oamr_lift_result_t;

typedef struct {
    uint32_t keepalive_us;    /* repeat period during a move, PROPOSED 100 ms (node 300 ms) */
    uint32_t status_stale_us; /* TPDO1 freshness, PROPOSED 300 ms (node sends every 100 ms) */
    uint8_t n_stops;          /* stop ids 0..n_stops-1, 3 (L1000/L1175/L1350) */
} oamr_lift_link_cfg_t;

typedef struct {
    oamr_lift_link_cfg_t cfg;
    bool configured;
    oamr_co_send_fn send;
    void *send_ctx;
    uint8_t seq;
    /* Active command (move or homing) kept alive while permitted. */
    bool active;
    uint8_t active_op;
    uint8_t active_stop;
    uint64_t last_tx_us;
    uint64_t cmd_us; /* first transmit of the active command */
    bool permit_prev;
    /* Status. */
    bool have_status;
    uint64_t status_us;
    uint8_t state;
    uint8_t flags;
    uint16_t position_raw;
    uint8_t last_seq_echo;
    uint8_t cmd_result;
    /* Counters. */
    uint32_t sent;
    uint32_t stops_sent;
    uint32_t rejected;
    uint32_t tx_failures;
    uint32_t bad_frames;
} oamr_lift_link_t;

bool oamr_lift_link_init(oamr_lift_link_t *l, const oamr_lift_link_cfg_t *cfg, oamr_co_send_fn send,
                         void *send_ctx);
/* TPDO1 of the node; true when consumed. Malformed frames are counted and
 * ignored (status stays as it was and goes stale). */
bool oamr_lift_link_on_frame(oamr_lift_link_t *l, const oamr_co_frame_t *f, uint64_t now_us);
/* Commands. permit: base_permit.permit of this tick. */
oamr_lift_result_t oamr_lift_link_move(oamr_lift_link_t *l, uint8_t stop_id, bool permit, uint64_t now_us);
oamr_lift_result_t oamr_lift_link_home(oamr_lift_link_t *l, bool permit, uint64_t now_us);
oamr_lift_result_t oamr_lift_link_stop(oamr_lift_link_t *l, uint64_t now_us);
oamr_lift_result_t oamr_lift_link_clear_fault(oamr_lift_link_t *l, bool base_stopped, uint64_t now_us);
/* Once per tick, after base_permit evaluation: keep-alive or STOP. */
void oamr_lift_link_tick(oamr_lift_link_t *l, bool permit, bool stop_request, uint64_t now_us);
/* Status known (fresh TPDO1) and, if known, moving (MOVING, HOMING, STOPPING). */
bool oamr_lift_link_known(const oamr_lift_link_t *l, uint64_t now_us);
bool oamr_lift_link_moving(const oamr_lift_link_t *l);

#ifdef __cplusplus
}
#endif
#endif /* OAMR_LIFT_LINK_H */

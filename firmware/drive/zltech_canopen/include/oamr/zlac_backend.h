/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZLAC_BACKEND_H
#define OAMR_ZLAC_BACKEND_H

/*
 * ZLTECH ZLAC8015D CANopen backend (profile zltech_canopen, Option A).
 *
 * What it sends on CAN1, and nothing else (bus-trace tests check it):
 *   - SDO initiate-upload requests (600h + node, byte 0 = 40h) for the pinned
 *     table (oamr/zlac_pinned_table.h), one at a time, continuously;
 *   - one RPDO1 frame (300h + node, 8 bytes: left I32, right I32 in drive
 *     target units) per call of set_wheel_velocities(), all zero while the
 *     backend's own inhibit is non-zero.
 * It never sends an SDO download, an NMT command or a controlword. Those are
 * lane H and live behind oamr/drive_safety_hooks.h.
 *
 * What it reads: SDO upload answers (580h + node), heartbeat (700h + node),
 * EMCY (80h + node), TPDO0 positions (180h + node), TPDO1 velocities
 * (280h + node), TPDO2 statusword (380h + node), and the bus state from the
 * board (bus-off flag).
 *
 * Without NMT start the drive stays pre-operational: it ignores the RPDO and
 * sends no TPDO, so the wheel feedback is never valid and the backend stays
 * inhibited (FEEDBACK) on a real drive. That is the PR 1 behaviour.
 */

#include "oamr/co_frame.h"
#include "oamr/co_hb_consumer.h"
#include "oamr/co_upload_sched.h"
#include "oamr/drive_backend.h"
#include "oamr/drive_units.h"
#include "oamr/zlac_pinned_table.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Every field has no default; 0 (or 0 sign) is rejected by init. */
typedef struct {
    uint8_t node_id;            /* 1..127; rc.2 hardware fact H2: 1 */
    int8_t left_sign;           /* +1/-1: drive-positive = robot forward. TODO(Evans) bench */
    int8_t right_sign;          /* +1/-1. TODO(Evans) bench (mirrored motor, likely -1) */
    oamr_drive_units_t units;   /* target_divisor = 2026h resolution value pinned by ruling */
    uint64_t sdo_timeout_us;    /* per SDO request. TODO(Evans) */
    uint8_t sdo_retries;        /* 0 is valid */
    uint64_t sdo_late_guard_us; /* needed when sdo_retries > 0 */
    uint64_t readback_max_age_us; /* a read older than this is UNVERIFIED. TODO(Evans) */
    uint64_t heartbeat_timeout_us; /* consumer timeout. TODO(Evans): D-24 proposes 300 ms */
    uint64_t feedback_max_age_us;  /* TPDO age limit. TODO(Evans): proposed 3 x 20 ms */
    float max_feedback_rpm;        /* |606Ch| above this is implausible. Proposed 1100 */
    oamr_co_send_fn send;
    void *send_ctx;
} oamr_zlac_config_t;

#define OAMR_ZLAC_FAULT_QUEUE 8u

typedef enum {
    OAMR_ZLAC_PIN_RESULT_NONE = 0,  /* not evaluated yet */
    OAMR_ZLAC_PIN_RESULT_MATCH,
    OAMR_ZLAC_PIN_RESULT_MISMATCH,
    OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH,
    OAMR_ZLAC_PIN_RESULT_UNVERIFIED, /* no valid fresh read */
    OAMR_ZLAC_PIN_RESULT_PENDING     /* read (or not) and reported; ruling open */
} oamr_zlac_pin_result_t;

typedef struct {
    oamr_zlac_pin_result_t result;
    bool read_valid;
    uint32_t value;
    uint8_t size;
    uint32_t abort_code;
} oamr_zlac_pin_report_t;

typedef struct {
    bool valid;
    int32_t raw; /* drive sign, 0.1 r/min */
    uint64_t sample_us;
} oamr_zlac_wheel_sample_t;

typedef struct {
    bool configured;
    oamr_zlac_config_t cfg;
    const oamr_zlac_pin_t *pins;
    uint8_t n_pins;
    oamr_co_object_t objects[OAMR_ZLAC_PINNED_MAX];
    oamr_co_upl_t sched;
    uint32_t sched_cycles_at_start;
    oamr_co_hb_consumer_t hb;
    oamr_co_hb_class_t hb_class;
    bool hb_was_alive;
    bool hb_seen_once;
    uint32_t bootups_seen;
    oamr_drive_readback_state_t readback;
    oamr_zlac_pin_report_t pin_reports[OAMR_ZLAC_PINNED_MAX];
    uint8_t first_bad;
    bool readback_reported;
    uint32_t readback_restarts;
    bool bus_off;
    uint32_t bus_off_events;
    bool sdo_hold; /* read-back paused for the safety module's SDO writes */
    /* Feedback. */
    oamr_zlac_wheel_sample_t vel[2];
    bool left_was_valid;
    bool right_was_valid;
    uint64_t last_vel_us;
    uint64_t last_pos_us;
    uint64_t last_sw_us;
    bool sw_valid;
    uint16_t statusword;
    bool sw_fault_latched_report;
    oamr_drive_counts_t counts;
    /* EMCY. */
    bool emcy_active;
    uint16_t emcy_code;
    uint8_t emcy_register;
    uint32_t emcy_count;
    /* Counters. */
    uint32_t frames_sent;
    uint32_t rpdo_sent;
    uint32_t sdo_requests_sent;
    uint32_t tx_failures;
    uint32_t rx_rejected;
    uint32_t nonzero_target_blocked; /* non-zero asked while inhibited */
    int32_t last_target_raw[2];
    /* Fault events. */
    oamr_drive_fault_report_t faults[OAMR_ZLAC_FAULT_QUEUE];
    uint8_t fault_head;
    uint8_t fault_count;
    uint32_t fault_overflows;
} oamr_zlac_backend_t;

extern const oamr_drive_backend_ops_t oamr_zlac_backend_ops;

/* Feed every frame received on the drive bus. Returns true if it was one of
 * the backend's frames (used or rejected). */
bool oamr_zlac_backend_on_frame(oamr_zlac_backend_t *backend, const oamr_co_frame_t *frame,
                                uint64_t now_us);

/* Board bus state, once per tick before poll. A falling edge (bus-off left)
 * restarts the boot read-back. */
void oamr_zlac_backend_set_bus_off(oamr_zlac_backend_t *backend, bool bus_off, uint64_t now_us);

/* SDO channel sharing with the safety module (lane H, firmware/safety).
 * While held, the read-back scheduler starts no new upload; idle is true once
 * held and no upload is outstanding, so the safety module may send one
 * download. Never held unless the safety module asks: PR 1 behaviour. */
void oamr_zlac_backend_sdo_hold(oamr_zlac_backend_t *backend, bool hold);
bool oamr_zlac_backend_sdo_idle(const oamr_zlac_backend_t *backend);

const char *oamr_zlac_pin_result_name(oamr_zlac_pin_result_t result);
const char *oamr_drive_readback_name(oamr_drive_readback_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZLAC_BACKEND_H */

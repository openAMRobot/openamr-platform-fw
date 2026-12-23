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
 *     backend's own inhibit is non-zero;
 *   - with configure_drive on: SDO expedited downloads (600h + node, byte 0 =
 *     2Fh, 2Bh or 23h) of pinned entries that have an owner value (write =
 *     true) or a ruling switched on, only when the read-back found them
 *     different, each followed by an upload of the same object; before the
 *     first write an NMT enter-pre-operational (000h, 80h node) if the drive
 *     reports operational (CiA 301: PDO mapping is written pre-operational);
 *   - with start_drive_nmt on: NMT start remote node (000h, 01h node) after a
 *     full read-back cycle is MATCH, then wait for an operational heartbeat.
 * It never sends a controlword (6040h), any other NMT command, a store
 * (2010h) or a target other than the RPDO. The CiA 402 enable transition
 * and the reaction to link loss are lane H, behind oamr/drive_safety_hooks.h.
 *
 * What it reads: SDO upload answers (580h + node), heartbeat (700h + node),
 * EMCY (80h + node), TPDO0 positions (180h + node), TPDO1 velocities
 * (280h + node), TPDO2 statusword (380h + node), and the bus state from the
 * board (bus-off flag).
 *
 * Without NMT start the drive stays pre-operational: it ignores the RPDO and
 * sends no TPDO, so the wheel feedback is never valid and the backend stays
 * inhibited (FEEDBACK) on a real drive. With every option off the backend
 * behaves as the read-only PR 1 backend.
 *
 * Rulings: the pinned entries awaiting an owner ruling stay PENDING unless
 * the matching member of oamr_zlac_rulings_t is set. All are off by default
 * (zeroed config). While any entry is PENDING the read-back is never MATCH,
 * so the NMT start is never sent.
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

/* One ruled value: off (enabled = false) by default. size 1, 2 or 4. */
typedef struct {
    bool enabled;
    uint8_t size;
    uint32_t value;
} oamr_zlac_ruled_value_t;

/* Named options for the pinned entries awaiting a ruling. Zero = all open. */
typedef struct {
    oamr_zlac_ruled_value_t comm_loss_ms;     /* 2000h:00, written and compared. TODO(Evans) */
    oamr_zlac_ruled_value_t heartbeat_ms;     /* 1017h:00, written and compared. TODO(Evans) */
    oamr_zlac_ruled_value_t x0_stop_reaction; /* 2026h:03, written and compared. TODO(Evans) */
    oamr_zlac_ruled_value_t x0_function;      /* 2030h:02, written and compared. TODO(Evans) */
    uint8_t statusword_size;           /* 6041h width: 0 open, else 2 or 4; size check only */
    uint8_t speed_resolution_subindex; /* 2026h: 0 open, else 5 or 6; the other is reported */
    uint8_t speed_resolution_size;     /* 1, 2 or 4 when the sub-index is set */
    uint32_t speed_resolution_value;   /* compared, never written */
} oamr_zlac_rulings_t;

/* Every field above `configure_drive` has no default; 0 (or 0 sign) is
 * rejected by init. The options below are off when zeroed. */
typedef struct {
    uint8_t node_id;            /* 1..127; rc.2 hardware fact H2: 1 */
    int8_t left_sign;           /* +1/-1: drive-positive = robot forward. TODO(Evans) bench */
    int8_t right_sign;          /* +1/-1. TODO(Evans) bench (mirrored motor, likely -1) */
    oamr_drive_units_t units;   /* target_divisor = 2026h resolution value pinned by ruling */
    uint64_t sdo_timeout_us;    /* per SDO request. TODO(Evans) */
    uint8_t sdo_retries;        /* 0 is valid */
    uint64_t sdo_late_guard_us; /* needed when sdo_retries > 0 */
    /* Optional pause of the read-back poll: the minimum time between the starts of two read-back requests. 0 (the default of a
     * zeroed config) is the behaviour of #95: the next request starts as soon as the last one has ended, so the poll runs at the
     * speed of the drive's answers. A value spaces the requests (a timeout and a retry of a request in flight are not delayed).
     * Only the read-back scheduler is paced: the writes of the configuration sequence and their verifying reads are not. */
    uint64_t readback_min_interval_us;
    /* Optional heartbeat fallback (off when zeroed: the behaviour of #95, which needs the drive's own heartbeat in pre-operational before it
     * writes anything). When on and the drive's heartbeat is absent, stale, or its 1017h differs from the wanted period at the decision to
     * write: (a) only if the read of 1018h:01 (identity) of this cycle MATCHED, so a device of this kind answers on the node; (b) write 1017h
     * = heartbeat_fallback_ms to the drive's RAM (an expedited download read back, never a store); (c) a heartbeat must then arrive within
     * 3 x heartbeat_fallback_ms of the verified write. Otherwise the sequence fails (OAMR_ZLAC_CFG_FAIL_IDENTITY, _HB_FALLBACK, or the
     * abort, timeout or verify reason of the write) and nothing else has been written. Once per configuration. */
    bool heartbeat_fallback;
    uint32_t heartbeat_fallback_ms; /* 1..65535 when heartbeat_fallback is on; the 1017h value to write */
    uint64_t readback_max_age_us; /* a read older than this is UNVERIFIED. TODO(Evans) */
    uint64_t heartbeat_timeout_us; /* consumer timeout. TODO(Evans): D-24 proposes 300 ms */
    uint64_t feedback_max_age_us;  /* TPDO age limit. TODO(Evans): proposed 3 x 20 ms */
    float max_feedback_rpm;        /* |606Ch| above this is implausible. Proposed 1100 */
    /* For SDO and NMT, success means acceptance by the CAN controller
     * (or simulated bus in tests). A software queue alone is insufficient. */
    oamr_co_send_fn send;
    void *send_ctx;
    /* Optional clock sample immediately after the controller accepts NMT. */
    uint64_t (*submission_us)(void *ctx);
    /* Optional board preflight for ordered SDOs. False leaves the current
     * request with the sequencer while a stop or a full FIFO delays it. */
    bool (*ordered_tx_ready)(void *ctx);
    /* Options (firmware owner to approve), off when zeroed. */
    bool configure_drive; /* write differing owner-valued entries, read each back */
    bool start_drive_nmt; /* NMT start remote node after a full read-back MATCH */
    oamr_zlac_rulings_t rulings;
    /* Board-specific pinned entries, optional (NULL and 0 = the table as it is). An entry with the same index and
     * sub-index as a PENDING entry of the pinned table REPLACES it (that is how a board rules a PENDING entry as
     * COMPARE without a write: write = false; a mismatch then fails the sequence with NOT_WRITABLE); any other entry
     * is APPENDED. An entry with the key of a COMPARE entry of the pinned table, or of an earlier extra entry, is
     * refused (INVALID): a board cannot weaken the table or list an object twice. Validation: a COMPARE entry has a
     * size of 1, 2 or 4 and an expected value and mask that fit in it; a PENDING or REPORT entry holds no value
     * (expected = 0, mask = 0, write = false, size 0 or 1, 2, 4). At most OAMR_ZLAC_PINNED_MAX entries in all, else
     * init returns INVALID. Added for the H723 board
     * (objects that the vendor routine V1.07 table does not hold: the regen thresholds 2027h:03/:04 and the J3 / brake
     * function 2030h:07/:08). The pinned table itself, and every test of it, is unchanged. */
    const oamr_zlac_pin_t *extra_pins;
    uint8_t n_extra_pins;
} oamr_zlac_config_t;

/* Configuration sequence. */
typedef enum {
    OAMR_ZLAC_CFG_READING = 0, /* waiting for a full read-back cycle */
    OAMR_ZLAC_CFG_WRITING,     /* downloads with read-back in progress */
    OAMR_ZLAC_CFG_OPERATIONAL, /* fresh heartbeat after accepted NMT start */
    OAMR_ZLAC_CFG_FAILED,      /* a write or its read-back failed, or a mismatch
                                  that cannot be written; until reconfigure() */
    OAMR_ZLAC_CFG_HELD         /* drive restart or bus-off recovery seen: read-back
                                  runs and reports, no write and no NMT start until
                                  oamr_zlac_backend_reconfigure() (recovery is the
                                  owner's decision, lane H) */,
    OAMR_ZLAC_CFG_CONFIG_VERIFIED, /* full read-back MATCH */
    OAMR_ZLAC_CFG_START_SUBMITTED, /* controller accepted NMT start */
    OAMR_ZLAC_CFG_START_TIMEOUT,
    OAMR_ZLAC_CFG_WAIT_PREOP,
    OAMR_ZLAC_CFG_HB_WRITE, /* heartbeat fallback: writing 1017h (needs no heartbeat) */
    OAMR_ZLAC_CFG_HB_WAIT   /* heartbeat fallback: waiting for the heartbeat to start (3 periods) */
} oamr_zlac_cfg_phase_t;

#define OAMR_ZLAC_MAX_WRITE_STEPS 48u

typedef struct {
    uint16_t index;
    uint8_t subindex;
    uint8_t size;
    uint32_t value;
} oamr_zlac_write_step_t;

typedef struct {
    oamr_zlac_cfg_phase_t phase;
    oamr_zlac_write_step_t steps[OAMR_ZLAC_MAX_WRITE_STEPS];
    uint8_t n_steps;
    uint8_t step;
    bool verifying;   /* download acknowledged, upload of the same object out */
    bool outstanding; /* a request is on the bus */
    uint8_t attempt;
    uint64_t sent_us;
    uint64_t tx_deferred_us;
    uint8_t write_rounds; /* write rounds in this configuration (at most 1) */
    uint32_t decided_cycle;
    uint64_t nmt_window_us;
    uint64_t nmt_attempt_us;
    uint64_t nmt_submitted_us;
    uint8_t nmt_attempts;
    bool fb_tried;        /* the heartbeat fallback has been used in this configuration */
    uint64_t fb_wait_us;  /* when the 1017h write was verified */
    /* Counters and the last failure, for the status line. */
    uint32_t downloads_sent;
    uint32_t downloads_ok;
    uint32_t verify_ok;
    uint32_t failures;
    uint32_t late_or_wrong;
    uint32_t nmt_start_sent;
    uint32_t nmt_preop_sent;
    uint16_t fail_index;
    uint8_t fail_subindex;
    uint8_t fail_reason; /* OAMR_ZLAC_CFG_FAIL_* */
    uint32_t fail_abort_code;
    uint32_t fail_read_value;
} oamr_zlac_cfg_state_t;

#define OAMR_ZLAC_CFG_FAIL_ABORT 1u        /* drive aborted a download or its upload */
#define OAMR_ZLAC_CFG_FAIL_TIMEOUT 2u      /* no answer after sdo_retries */
#define OAMR_ZLAC_CFG_FAIL_VERIFY 3u       /* read back differs from the written value */
#define OAMR_ZLAC_CFG_FAIL_NOT_WRITABLE 4u /* mismatch on an entry with no owner value */
#define OAMR_ZLAC_CFG_FAIL_TX 5u           /* send failed after sdo_retries */
#define OAMR_ZLAC_CFG_FAIL_STEPS 6u        /* write list longer than the step table */

#define OAMR_ZLAC_CFG_FAIL_START_CONFIRM 7u
#define OAMR_ZLAC_CFG_FAIL_PREOP_CONFIRM 8u
#define OAMR_ZLAC_CFG_FAIL_IDENTITY 9u    /* fallback wanted, 1018h:01 did not read back as the expected device */
#define OAMR_ZLAC_CFG_FAIL_HB_FALLBACK 10u /* 1017h written and verified, no heartbeat within 3 periods */

#define OAMR_ZLAC_FAULT_QUEUE 8u

typedef enum {
    OAMR_ZLAC_PIN_RESULT_NONE = 0,  /* not evaluated yet */
    OAMR_ZLAC_PIN_RESULT_MATCH,
    OAMR_ZLAC_PIN_RESULT_MISMATCH,
    OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH,
    OAMR_ZLAC_PIN_RESULT_UNVERIFIED, /* no valid fresh read */
    OAMR_ZLAC_PIN_RESULT_PENDING,    /* read (or not) and reported; ruling open */
    OAMR_ZLAC_PIN_RESULT_REPORTED    /* read and reported, not compared (ruled out) */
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
    const oamr_zlac_pin_t *pins; /* points at pin_table (rulings applied) */
    uint8_t n_pins;
    oamr_zlac_pin_t pin_table[OAMR_ZLAC_PINNED_MAX];
    oamr_zlac_cfg_state_t cfgseq;
    oamr_co_object_t objects[OAMR_ZLAC_PINNED_MAX];
    oamr_co_upl_t sched;
    uint32_t sched_cycles_at_start;
    oamr_co_hb_consumer_t hb;
    oamr_co_hb_class_t hb_class;
    bool hb_was_alive;
    uint64_t session_us;
    uint32_t session_generation;
    uint32_t bootups_seen;
    oamr_drive_readback_state_t readback;
    uint64_t oldest_matching_pin_us;
    oamr_zlac_pin_report_t pin_reports[OAMR_ZLAC_PINNED_MAX];
    uint8_t first_bad;
    bool readback_reported;
    uint32_t readback_restarts;
    bool bus_off;
    bool bus_start_failed;
    bool bus_error_passive;
    bool bus_tx_failed;
    uint8_t target_tx_fail_streak;
    uint32_t bus_off_events;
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
 * the backend's frames (used or rejected). now_us is the capture timestamp
 * in the same clock domain as poll(). */
bool oamr_zlac_backend_on_frame(oamr_zlac_backend_t *backend, const oamr_co_frame_t *frame,
                                uint64_t now_us);

/* Board bus state, once per tick before poll. A falling edge (bus-off left)
 * restarts the boot read-back. */
void oamr_zlac_backend_set_bus_off(oamr_zlac_backend_t *backend, bool bus_off, uint64_t now_us);
/* Additional adapter observations; independent of bus-off recovery. */
void oamr_zlac_backend_set_transport_health(oamr_zlac_backend_t *backend,
                                          bool start_failed, bool error_passive, bool tx_failed);

const char *oamr_zlac_pin_result_name(oamr_zlac_pin_result_t result);
const char *oamr_zlac_cfg_phase_name(oamr_zlac_cfg_phase_t phase);

/* Start the configuration sequence again (read-back, writes if enabled, NMT
 * start if enabled). configure() starts it at boot; after a drive restart or
 * a bus-off recovery only the owner's recovery code calls it. Returns false
 * while bus-off or not configured. */
bool oamr_zlac_backend_reconfigure(oamr_zlac_backend_t *backend, uint64_t now_us);
const char *oamr_drive_readback_name(oamr_drive_readback_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZLAC_BACKEND_H */

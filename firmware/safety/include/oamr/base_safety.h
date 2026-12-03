/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BASE_SAFETY_H
#define OAMR_BASE_SAFETY_H
/*
 * Base controller safety supervisor: the real permit provider behind
 * oamr/drive_safety_hooks.h (fw3-safety-base, RC2-F).
 *
 * LANE H DRAFT. Needs two human approvals, one of them Evans. Not to be
 * flashed on a robot before that approval. The hardwired E-stop (K1/K2,
 * PNOZ) acts outside firmware and is never replaced by anything here; the
 * firmware observes and reports.
 *
 * One owner of motion permission: the rev 5 state machine (safety_sm.h, the
 * #50 table). This module turns board inputs into its events, answers the
 * four hooks, and owns every write to the drive: NMT start of the drive node,
 * controlword 6040h, and the optional 2000h/1017h/2010h writes.
 *
 * Every ruling is a parameter with no effect until set. With the default
 * configuration (oamr_base_safety_default_config) the module:
 *   - never answers GRANTED,
 *   - sends no frame at all (no NMT, no SDO download, no controlword),
 * so drive bus traffic and wheel targets are exactly those of PR 1 (proven
 * by tests/host/safety/test_base_safety.c, test_options_off_is_pr1).
 *
 * Every unknown denies: missing parameter, stale or missing input, drive
 * state not OPERATION_ENABLED, statusword invalid, read-back not MATCH,
 * heartbeat not ALIVE, bus-off, feedback invalid, lift state unknown while
 * lift blocking is on.
 *
 * Pure C11, no HAL. Time is microseconds of the control tick clock.
 */
#include "oamr/co_frame.h"
#include "oamr/drive_safety_hooks.h"
#include "oamr/safety_sm.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Ruling parameters. Values in comments are PROPOSED, not ruled. */
typedef struct {
    bool motion_enable;             /* master switch, default false: PR 1 behaviour */
    uint8_t drive_node_id;          /* rc.2 fact H2: 1 */
    uint32_t cmd_timeout_us;        /* command watchdog, proposed 200 ms; 0 = never fresh */
    uint32_t host_timeout_us;       /* host heartbeat/session, TODO(Evans); 0 = never
                                       fresh */
    uint32_t estop_diag_timeout_us; /* E-stop diagnostic freshness, TODO(Evans) */
    uint32_t drive_timeout_us;      /* controller side: OPERATION_ENABLED must be reached
                                       within this after the request, proposed 300 ms */
    /* 6041h width (16 or 32 bit) is not a parameter here: this module reads
     * bits 0..6 only, identical in both widths; the width ruling changes the
     * pinned TPDO map of the backend (zlac_pinned_table.c), not this code. */
    bool nmt_start_drive;    /* send NMT start to the drive node */
    uint16_t link_loss_ms;   /* 2000h, proposed 250; 0 = do not write */
    uint16_t heartbeat_ms;   /* 1017h, proposed 100; 0 = do not write */
    bool save_params;        /* 2010h = 1 after the writes; default false */
    uint32_t sdo_timeout_us; /* per download, proposed 50 ms */
    uint32_t cw_repeat_us;   /* controlword repeat until confirmed, proposed 50 ms */
    /* RESET NO2 input (rev 5 5.1, 5.2). */
    uint32_t debounce_us;       /* RESET and SAFETY_OK debounce, 20 ms (rev 5 5.2) */
    uint32_t reset_invalid_us;  /* RESET high longer: INPUT_INVALID, 2 s (rev 5 5.1) */
    uint32_t reset_hold_us;     /* 5 s (rev 5 T8) */
    bool reset_hold_action;     /* named option, default false: a 5 s hold raises
                                   reset_hold_5s (row R1: LOCKED, reboot_pending
                                   reported; the firmware never reboots itself) */
    uint32_t qualify_window_us; /* SAFETY_OK qualification window, 1 s (rev 5 5.2) */
    uint32_t qualify_hold_us;   /* SAFETY_OK high held, 20 ms (rev 5 5.2) */
    bool c3_wcm_blocks_run;     /* CONFLICT C3 option, default false */
    float stop_wheel_rad_s;     /* |wheel| below this counts as stopped, TODO(Evans);
                                   #20 proposes 0.01 m/s at the base */
    uint32_t stop_hold_us;      /* stopped for this long, #20 proposes 500 ms */
    bool lift_blocks_base;      /* base motion denied while the lift moves or its state
                                   is unknown; proposed true (P-03 interlock), default
                                   false */
} oamr_base_safety_cfg_t;

/* Board inputs, sampled once per control tick. valid = the board could read
 * the pin (false: INPUT_INVALID MISSING). */
typedef struct {
    bool safety_ok_valid;
    bool safety_ok; /* Y32: PNOZ safety contacts closed */
    bool reset_valid;
    bool reset_high; /* RESET NO2 pressed */
    bool lift_known; /* CTL-017 status fresh */
    bool lift_moving;
    bool bms_ok;       /* BMS fresh and no warning/fault (rev 5 T6); false = unknown */
    bool wheels_valid; /* both wheel speeds measured and fresh */
    float wheel_l_rad_s;
    float wheel_r_rad_s;
} oamr_base_safety_inputs_t;

typedef enum {
    OAMR_BS_CIA_IDLE = 0,  /* no controlword sent by this module */
    OAMR_BS_CIA_PREPARE,   /* request accepted, about to send shutdown */
    OAMR_BS_CIA_SHUTDOWN,  /* 0x06 sent, waiting READY_TO_SWITCH_ON */
    OAMR_BS_CIA_SWITCH_ON, /* 0x07 sent, waiting SWITCHED_ON */
    OAMR_BS_CIA_ENABLE,    /* 0x0F sent, waiting OPERATION_ENABLED */
    OAMR_BS_CIA_ENABLED,
    OAMR_BS_CIA_DISABLING /* 0x06 sent until the drive confirms */
} oamr_bs_cia_t;

#define OAMR_BS_EVQ 16u

typedef struct {
    oamr_base_safety_cfg_t cfg;
    bool configured;
    oamr_sm_t sm;
    oamr_co_send_fn send;
    void *send_ctx;
    /* SDO channel shared with the read-back scheduler of the backend. */
    bool (*sdo_channel_free)(void *ctx);
    void (*sdo_hold)(void *ctx, bool hold);
    void *sdo_ctx;
    /* Events collected since the last tick. */
    oamr_sm_event_in_t evq[OAMR_BS_EVQ];
    uint8_t evq_n;
    uint32_t evq_overflow;
    /* Host. */
    uint32_t session;
    uint32_t last_seq;
    uint64_t host_us;
    bool host_alive;
    uint64_t estop_diag_us;
    bool estop_diag_ok;
    /* Command watchdog. */
    bool cmd_was_fresh;
    uint64_t cmd_us;
    /* RESET input. */
    bool reset_raw;
    uint64_t reset_raw_us;
    bool reset_stable;
    uint64_t reset_pressed_us;
    bool reset_invalid_sent;
    bool reset_hold_sent;
    bool reset_seen_low;
    bool qualifying;
    bool safety_stable;
    uint64_t safety_raw_us;
    bool safety_raw;
    bool safety_init;
    uint64_t run_entry_us;
    uint64_t stopped_since_us;
    bool stopped_since_valid;
    bool lock_disable;
    bool cmd_stale_pending;
    uint64_t qualify_start_us;
    uint64_t safety_high_since_us;
    bool safety_prev;
    bool safety_prev_valid;
    /* Drive. */
    oamr_drive_state_request_t request;
    uint64_t request_us;
    oamr_drive_safety_view_t view;
    bool view_valid;
    oamr_bs_cia_t cia;
    uint8_t cia_ack; /* controlword downloads acknowledged in this sequence */
    uint16_t sdo_value;
    uint64_t cia_sent_us;
    uint16_t cw_last;
    bool nmt_sent;
    uint8_t param_step;
    bool sdo_busy;
    uint16_t sdo_index;
    uint8_t sdo_sub;
    uint64_t sdo_sent_us;
    bool sdo_held;
    bool fault_reset_req;
    bool param_failed;
    bool reset_missing;
    bool diag_was_ok;
    oamr_sm_state_t last_state;
    oamr_base_safety_inputs_t in;
    /* Counters and evidence. */
    uint32_t sdo_ok;
    uint32_t sdo_aborts;
    uint32_t sdo_timeouts;
    uint32_t cw_sent;
    uint32_t tx_failures;
    uint32_t granted;
    uint32_t denied;
    uint32_t drive_timeouts;
    uint32_t faults_seen;
} oamr_base_safety_t;

/* Every value off or zero except the timing facts of rev 5 (20 ms, 1 s, 2 s,
 * 5 s) and the node id. motion_enable false. */
void oamr_base_safety_default_config(oamr_base_safety_cfg_t *cfg);
/* The PROPOSED values of the rulings (still off: motion_enable false). For
 * the SIL profile and for Evans to review in one place. */
void oamr_base_safety_proposed_config(oamr_base_safety_cfg_t *cfg);

/* send: drive bus transmit. sdo_channel_free/sdo_hold: may be NULL only
 * while no SDO write is configured (link_loss_ms, heartbeat_ms, controlword
 * writes need them); NULL with motion_enable makes init fail closed. */
bool oamr_base_safety_init(oamr_base_safety_t *s, const oamr_base_safety_cfg_t *cfg, oamr_co_send_fn send,
                           void *send_ctx, bool (*sdo_channel_free)(void *), void (*sdo_hold)(void *, bool),
                           void *sdo_ctx, uint8_t boot_cause);

/* Hook table bound to s, to pass to oamr_drive_control_init. Returns NULL
 * (no provider: PR 1 exactly) unless cfg.motion_enable is set and init
 * succeeded. */
const oamr_drive_safety_hooks_t *oamr_base_safety_hooks(oamr_base_safety_t *s,
                                                        oamr_drive_safety_hooks_t *storage);

/* Host side (I8 adapter calls these on receipt). */
void oamr_base_safety_host_session(oamr_base_safety_t *s, uint32_t session, uint64_t now_us);
void oamr_base_safety_host_heartbeat(oamr_base_safety_t *s, uint32_t session, uint64_t now_us);
/* ui_stop, ui_resume, jetson_stop_release, charge_cmd, charge_cmd_removed,
 * charger_ack: checked for session and sequence (rev 5 3.1). */
void oamr_base_safety_host_event(oamr_base_safety_t *s, oamr_sm_event_t ev, uint32_t session, uint32_t seq);
void oamr_base_safety_estop_diag(oamr_base_safety_t *s, bool released, uint64_t now_us);
/* Raw event for inputs owned by other modules (bms_fault, wcm_fault, ...). */
void oamr_base_safety_raise(oamr_base_safety_t *s, oamr_sm_event_t ev, uint8_t param);

/* Frames from the drive bus. Returns true when the frame was the answer to
 * this module's SDO download (then it must not go to the backend). */
bool oamr_base_safety_on_frame(oamr_base_safety_t *s, const oamr_co_frame_t *f, uint64_t now_us);

/* Once per control tick, before oamr_drive_control_tick(): inputs, events,
 * state machine step, then one CiA 402 / parameter-write action if the SDO
 * channel is free. Uses the drive view of the previous tick. */
void oamr_base_safety_tick(oamr_base_safety_t *s, const oamr_base_safety_inputs_t *in, uint64_t now_us);

bool oamr_base_safety_drive_enabled(const oamr_base_safety_t *s);
const char *oamr_bs_cia_name(oamr_bs_cia_t c);

#ifdef __cplusplus
}
#endif
#endif /* OAMR_BASE_SAFETY_H */

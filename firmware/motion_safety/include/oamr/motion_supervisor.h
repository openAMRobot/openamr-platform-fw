/* SPDX-License-Identifier: MIT */
#ifndef OAMR_MOTION_SUPERVISOR_H
#define OAMR_MOTION_SUPERVISOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The motion supervisor: the board's implementation of "lane H" behind the drive-path hooks of #95 (oamr/drive_safety_hooks.h). It owns the
 * only things that can move the robot: the enable (the CiA 402 controlword sequence) and every stop. Portable: no HAL, no CAN driver, no
 * clock of its own; the board calls it once per main-loop pass and gives it the time and what it sees.
 *
 * Rules (owner, 17 Dec):
 *   - the drive comes up disabled; motion needs ALL of: a deliberate enable request from the host (an EDGE of a counter), the debounced Y32
 *     contacts CLOSED, the read-back check passed with the rulings approved, the ZLAC heartbeat alive, fresh encoders (feedback of both wheels),
 *     a live host (heartbeat), a fresh command, and a drive in "switch on disabled" without a fault;
 *   - an enable request that arrives while one of them is missing is REFUSED and consumed: nothing waits for the conditions to come back;
 *   - after any stop (Y32 open or unknown, ZLAC heartbeat lost, host heartbeat lost, /cmd_vel stale, a drive fault, a read-back failure, feedback
 *     lost, a bus failure, an enable that the drive did not follow) the supervisor is DISABLED with its cause, and only a NEW enable request,
 *     with every condition true at that time, enables again. Y32 returning to closed, a held counter, the drive recovering: none of them does.
 *
 * Stop responses (the table is in docs/hardware/stm32h723/zlac-drive-path.md):
 *   IMMEDIATE  Y32 open or unknown, ZLAC heartbeat lost, drive fault, read-back failure, feedback lost, bus failure, drive left operation enabled:
 *              the FIRST frame of the stop sequence is the controlword "disable voltage" (6040h = 0x0000, SDO download) sent in the pass in which the
 *              cause is seen; the zero-velocity RPDO follows at once; the controlword is repeated until the statusword confirms.
 *   CONTROLLED /cmd_vel stale, host heartbeat lost: the targets ramp to zero at the deceleration limit (the drive-control rate limiter, fed a zero
 *              command), then the same disable.
 */

#define OAMR_CW_DISABLE_VOLTAGE 0x0000u
#define OAMR_CW_SHUTDOWN 0x0006u
#define OAMR_CW_SWITCH_ON 0x0007u
#define OAMR_CW_ENABLE_OPERATION 0x000Fu

/* CiA 402 state from the statusword (CiA 402 table of state patterns, masks 0x4F and 0x6F). */
typedef enum {
    OAMR_CIA402_UNKNOWN = 0,
    OAMR_CIA402_NOT_READY,
    OAMR_CIA402_SWITCH_ON_DISABLED,
    OAMR_CIA402_READY_TO_SWITCH_ON,
    OAMR_CIA402_SWITCHED_ON,
    OAMR_CIA402_OPERATION_ENABLED,
    OAMR_CIA402_QUICK_STOP_ACTIVE,
    OAMR_CIA402_FAULT_REACTION_ACTIVE,
    OAMR_CIA402_FAULT
} oamr_cia402_t;

oamr_cia402_t oamr_cia402_decode(uint16_t statusword);

typedef enum {
    OAMR_MOTION_DISABLED = 0,
    OAMR_MOTION_ENABLING = 1, /* the controlword sequence is running */
    OAMR_MOTION_ENABLED = 2,
    OAMR_MOTION_STOPPING = 3, /* controlled stop: the targets ramp to zero */
    OAMR_MOTION_DISABLING = 4 /* the disable controlword is out and not yet confirmed */
} oamr_motion_state_t;

typedef enum {
    OAMR_STOP_NONE = 0,
    OAMR_STOP_BOOT = 1,
    OAMR_STOP_Y32 = 2,
    OAMR_STOP_ZLAC_HEARTBEAT = 3,
    OAMR_STOP_HOST_HEARTBEAT = 4,
    OAMR_STOP_CMD_VEL_STALE = 5,
    OAMR_STOP_DRIVE_FAULT = 6,
    OAMR_STOP_READBACK = 7,
    OAMR_STOP_FEEDBACK = 8,
    OAMR_STOP_BUS = 9,
    OAMR_STOP_ENABLE_FAILED = 10, /* the drive did not follow the enable sequence in time, or left it */
    OAMR_STOP_COUNT = 11
} oamr_stop_cause_t;

typedef enum {
    OAMR_Y32_STATE_UNKNOWN = 0,
    OAMR_Y32_STATE_OPEN = 1,
    OAMR_Y32_STATE_CLOSED = 2
} oamr_motion_y32_t;

/* Why an enable request was refused (bits of oamr_motion_t.last_reject). */
#define OAMR_REJECT_Y32 0x0001u
#define OAMR_REJECT_RULINGS 0x0002u
#define OAMR_REJECT_READBACK 0x0004u
#define OAMR_REJECT_ZLAC_HEARTBEAT 0x0008u
#define OAMR_REJECT_FEEDBACK 0x0010u
#define OAMR_REJECT_HOST_HEARTBEAT 0x0020u
#define OAMR_REJECT_NO_COMMAND 0x0040u
#define OAMR_REJECT_DRIVE_STATE 0x0080u /* not in switch on disabled, or a fault */
#define OAMR_REJECT_CONFIG 0x0100u      /* geometry, limits, counts per revolution not set or invalid */
#define OAMR_REJECT_NOT_CONFIGURED 0x0200u /* the drive path has not finished its boot configuration */
#define OAMR_REJECT_BUS 0x0400u
#define OAMR_REJECT_STOP_UNCONFIRMED 0x0800u /* the last disable is not confirmed by the drive */
#define OAMR_REJECT_NOT_DISABLED 0x1000u     /* already enabled or enabling or stopping (the request is ignored) */

typedef struct {
    uint64_t enable_step_timeout_us; /* after each controlword: the drive has this long to show the next state */
    uint64_t ramp_max_us;            /* controlled stop: longest wait for the targets to reach zero */
    uint64_t disable_retry_us;       /* the disable controlword is sent again after this long without confirmation */
} oamr_motion_config_t;

typedef struct {
    /* true when the CAN controller accepted the frame (the board's guard decides what may go out) */
    bool (*send_controlword)(void *ctx, uint16_t controlword);
    /* a velocity RPDO with both targets zero; true when accepted */
    bool (*send_zero_targets)(void *ctx);
    void *ctx;
} oamr_motion_ops_t;

typedef struct {
    uint64_t now_us;
    oamr_motion_y32_t y32;
    bool host_alive;
    bool cmd_fresh;
    bool enable_edge;        /* one request this pass (consumed by the call) */
    bool readback_match;     /* the drive path's read-back: every object read and equal */
    bool rulings_approved;
    bool zlac_hb_alive;
    bool feedback_valid;     /* both wheels */
    bool statusword_valid;
    uint16_t statusword;
    bool drive_fault;        /* a fault event reported by the backend, EMCY, a fault code */
    bool bus_ok;             /* not bus-off, no start failure, no transmit failure */
    bool config_ok;          /* geometry, limits, odometry, counts per revolution valid */
    bool drive_configured;   /* the boot configuration is finished (the drive has been started) */
    bool wheels_stopped;     /* the targets sent have reached zero (the ramp of a controlled stop is done) */
} oamr_motion_inputs_t;

typedef struct {
    oamr_motion_config_t cfg;
    oamr_motion_ops_t ops;
    oamr_motion_state_t state;
    oamr_stop_cause_t cause;      /* why the last stop happened; BOOT after reset */
    oamr_stop_cause_t pending;    /* a cause reported from outside (drive fault events), taken at the next pass */
    uint8_t step;                 /* enable sequence: 0 shutdown, 1 switch on, 2 enable operation */
    bool step_sent;
    uint64_t step_us;
    uint64_t stop_us;             /* when the cause was seen */
    uint64_t first_frame_us;      /* the first frame of the stop sequence that the controller accepted, 0 = none yet */
    uint64_t enabled_us;
    bool disable_pending;         /* the disable controlword was not accepted yet */
    uint64_t disable_sent_us;
    uint32_t disable_attempts;
    uint16_t last_cw;
    uint32_t last_reject;
    uint32_t enables_accepted;
    uint32_t enables_rejected;
    uint32_t enables_ignored;
    uint32_t stops[OAMR_STOP_COUNT];
    uint32_t controlwords_sent;
    uint32_t disables_unconfirmed;  /* disable controlwords repeated because the drive had not confirmed */
    uint32_t cw_acks;
    uint32_t cw_aborts;
} oamr_motion_t;

void oamr_motion_init(oamr_motion_t *m, const oamr_motion_config_t *cfg, const oamr_motion_ops_t *ops);

/* Once per main-loop pass, before the drive-control tick of the same pass. */
void oamr_motion_tick(oamr_motion_t *m, const oamr_motion_inputs_t *in);

/* An event from outside (a fault the backend reported): the next tick stops with this cause when the supervisor is enabling or enabled. */
void oamr_motion_report(oamr_motion_t *m, oamr_stop_cause_t cause);

/* The answer of the drive to a controlword write (an SDO response for 6040h): counted; an abort during the enable sequence stops it. */
void oamr_motion_on_controlword_response(oamr_motion_t *m, bool ok);

/* The permit of the drive-control hook: targets other than zero may be passed. */
bool oamr_motion_permit(const oamr_motion_t *m);

/* The controlled stop is running: the command is zero (the drive-control rate limiter ramps the targets down). */
bool oamr_motion_force_zero_command(const oamr_motion_t *m);

const char *oamr_stop_cause_name(oamr_stop_cause_t cause);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_MOTION_SUPERVISOR_H */

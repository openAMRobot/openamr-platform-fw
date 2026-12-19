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
 * Stop types (owner, 18 Dec; ONE table, oamr_stop_type() and docs/hardware/stm32h723/zlac-motion-path.md section 5):
 *   QUICK STOP       the controlled causes: /cmd_vel stale, host heartbeat lost, a permit denied to the supervisor (permit_denied), the low-battery rule FW-6
 *                    (battery_inhibit). The first frame is the CiA 402 controlword "quick stop" (6040h = 0x0002, transition 11 of the state machine,
 *                    CiA 402 / IEC 61800-7-201); the zero-velocity RPDO follows at once; the drive brakes at its own quick-stop deceleration (6085h,
 *                    option code 605Ah: drive settings, TODO(Evans) until read on the real drive). The supervisor then waits for the standstill
 *                    (wheels_stopped: the shared base_stopped rule) or for the drive to leave quick stop by itself, or for ramp_max_us, and sends
 *                    "disable voltage" (transition 12); the drive ends in "switch on disabled".
 *   DISABLE VOLTAGE  Y32 open or unknown, ZLAC heartbeat lost (power loss), drive fault, read-back failure; and, not named by the owner, feedback lost, bus
 *                    failure, an enable that the drive did not follow (a controlled stop needs the bus and the feedback): the FIRST frame is the controlword
 *                    "disable voltage" (6040h = 0x0000, transition 9 or 10), sent in the pass in which the cause is seen; the zero-velocity RPDO follows at
 *                    once; the controlword is repeated until the statusword confirms.
 * A cause seen while the drive is not yet operation enabled (the enable sequence) is always disable voltage: nothing is moving and quick stop is a
 * transition of "operation enabled" only. An immediate cause during a quick stop wins and sends disable voltage.
 *
 * Fault reset (owner, 18 Dec): an enable request NEVER resets a drive fault. A drive fault latches (fault_latched) and the enable is refused with
 * OAMR_REJECT_FAULT_LATCHED. The fault reset is a separate, deliberate request (fault_reset_edge: a change of fault_reset_seq of the host interface):
 * in DISABLED, with the bus and the drive's heartbeat alive, it sends the controlword 0x0080 (bit 7, transition 15: "fault" to "switch on disabled") when
 * the statusword shows the fault state, and clears the latch when the drive shows "switch on disabled" with the fault gone. It enables nothing; a fresh enable request follows.
 *
 * Interim rule (owner, 18 Dec, until the bench shows whether a reset is needed to clear the EMCY): while an EMCY is active (emcy_active) a fault reset request is
 * REFUSED AND CONSUMED: the reason (OAMR_REJECT_EMCY_ACTIVE) is in last_fault_reset_reject, no 0x0080 is sent, the latch stays, and a reset that is already running
 * does not finish as a success while the fault persists (fault_resets_failed). The recovery is: a fresh reset request after the refusal, a fresh "switch on
 * disabled" with the fault gone, then a separate fresh enable request.
 */

#define OAMR_CW_DISABLE_VOLTAGE 0x0000u
#define OAMR_CW_QUICK_STOP 0x0002u
#define OAMR_CW_SHUTDOWN 0x0006u
#define OAMR_CW_SWITCH_ON 0x0007u
#define OAMR_CW_ENABLE_OPERATION 0x000Fu
#define OAMR_CW_FAULT_RESET 0x0080u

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
    OAMR_STOP_PERMIT_DENIED = 11, /* a permit input of the supervisor (permit_denied) went false while enabled */
    OAMR_STOP_BATTERY = 12,       /* the low-battery rule FW-6 asks for an inhibit (battery_inhibit) */
    OAMR_STOP_COUNT = 13
} oamr_stop_cause_t;

typedef enum {
    OAMR_STOP_TYPE_NONE = 0,
    OAMR_STOP_TYPE_QUICK_STOP = 1,
    OAMR_STOP_TYPE_DISABLE_VOLTAGE = 2
} oamr_stop_type_t;

/* The one table: the stop type of each cause (see the header comment). NONE for OAMR_STOP_NONE and OAMR_STOP_BOOT. */
oamr_stop_type_t oamr_stop_type(oamr_stop_cause_t cause);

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
#define OAMR_REJECT_FAULT_LATCHED 0x2000u    /* a drive fault is latched (or its reset is running): only a fault reset request clears it */
#define OAMR_REJECT_BATTERY 0x4000u          /* the low-battery rule FW-6 inhibits motion (battery_inhibit) */
#define OAMR_REJECT_PERMIT 0x8000u           /* a permit input of the supervisor is denied (permit_denied) */
#define OAMR_REJECT_EMCY_ACTIVE 0x10000u     /* an EMCY of the drive is active: an enable and a fault reset request are refused (the reset is refused and consumed, owner, 18 Dec) */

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
    bool fault_reset_edge;   /* one fault reset request this pass (a change of fault_reset_seq), consumed by the call; never enables */
    bool permit_denied;      /* a permit input of the supervisor is denied (the lift permit of Phase 3 will use it): refuses an enable, stops an enabled drive */
    bool battery_inhibit;    /* board_bms_motion_inhibit(): FW-6 and the state of the battery; true until the battery is known */
    bool readback_match;     /* the drive path's read-back: every object read and equal */
    bool rulings_approved;
    bool zlac_hb_alive;
    bool feedback_valid;     /* both wheels */
    bool statusword_valid;
    uint16_t statusword;
    bool drive_fault;        /* a fault event reported by the backend, EMCY, a fault code */
    bool emcy_active;        /* an EMCY of the drive is active (also part of drive_fault): refuses an enable and a fault reset request, checked apart from a fault that 0x0080 can clear */
    bool bus_ok;             /* not bus-off, no start failure, no transmit failure */
    bool config_ok;          /* geometry, limits, odometry, counts per revolution valid */
    bool drive_configured;   /* the boot configuration is finished (the drive has been started) */
    bool wheels_stopped;     /* standstill from the drive's feedback: the shared base_stopped rule (both wheels below the threshold for the hold time) */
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
    uint64_t first_frame_us;      /* the REQUEST time of the first frame of the stop sequence: when the controller accepted it (the enqueue), 0 = none yet. Not the bus time: the bus time is kept by the transmit tracker of the board (finding H2) */
    uint64_t confirm_us;          /* the time at which the drive's own statusword first showed that the stop took effect (no longer "operation enabled") after the first frame, 0 = not yet: the confirmation by the drive, apart from the request and the bus time. PROVISIONAL: a supervisor that is DISABLED with a first frame and no confirmation also sets it (the root cause of the Renode failures that led to this rule was not found; see motion_supervisor.c) */
    uint64_t enabled_us;
    bool qs_pending;              /* the quick-stop controlword was not accepted yet */
    uint64_t qs_sent_us;
    uint32_t qs_attempts;
    bool fault_latched;           /* a drive fault: only a fault reset request clears it */
    bool fr_pending;              /* the fault reset controlword is out and the drive has not shown "switch on disabled" */
    uint64_t fr_us;
    uint32_t last_fault_reset_reject;
    oamr_stop_type_t stop_type;   /* the type of the last stop */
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
    uint32_t quick_stops_sent;
    uint32_t quick_stops_repeated;
    uint32_t fault_reset_requests;
    uint32_t fault_resets_done;
    uint32_t fault_resets_refused;
    uint32_t fault_resets_ignored;
    uint32_t fault_resets_failed;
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

/* The quick stop is running: the command is zero (the drive brakes at its own deceleration; the permit is already withdrawn, only zero targets go out). */
bool oamr_motion_force_zero_command(const oamr_motion_t *m);

const char *oamr_stop_cause_name(oamr_stop_cause_t cause);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_MOTION_SUPERVISOR_H */

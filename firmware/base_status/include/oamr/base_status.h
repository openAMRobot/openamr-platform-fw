/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BASE_STATUS_H
#define OAMR_BASE_STATUS_H

#include "oamr/motion_supervisor.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The content of the two status topics of the I8 base controller, /base/status and /base/aux_status (openamr_base_msgs of openamrobot-interfaces, the proposal of
 * PR #38, head 04981e8: BaseStatus, BaseAuxStatus, BaseFault, BaseSubsystemStatus, BaseMotionConstraint; I8 rev 3 frozen on 6 Nov, rev 4 and 5 addenda). Portable C
 * with no ROS type: the board's micro-ROS adapter copies these structs field by field into the generated message types. The field names and the values of the
 * constants are the message's; nothing is redefined here, and a value that the firmware does not know is the message's 0 (UNKNOWN).
 *
 * Rules of the contract that this module keeps: 0 is UNKNOWN; an unset, stale or unavailable value never reads as healthy, safe or as an observed E-stop;
 * freshness is the consumer's local receipt time (header.stamp is not set by the firmware); boot_id changes on every boot; sequence is +1 per message.
 *
 * What is NOT here, because the message has no field for it (the interface proposal says so: "base-stopped evidence is not defined as a message in this
 * candidate"): base_stopped. It is computed (oamr_base_stopped_t) and held in the board's status record by symbol, and waits for a field (PROVISIONAL, B5).
 */

#define OAMR_BASE_CONTRACT_VERSION 1u
#define OAMR_BASE_FAULT_MAX 16u
#define OAMR_BASE_SUBSYSTEM_MAX 16u
#define OAMR_BASE_CONSTRAINT_MAX 8u

/* OBS_* of the messages. */
#define OAMR_OBS_UNKNOWN 0u
#define OAMR_OBS_NO 1u
#define OAMR_OBS_YES 2u

/* BaseFault codes (fault group 18001..) used here. */
#define OAMR_FAULT_BASE_COMMAND_TIMEOUT 18001u
#define OAMR_FAULT_BASE_HOST_LINK_LOST 18002u
#define OAMR_FAULT_DRIVER_COMM_LOST 18003u
#define OAMR_FAULT_DRIVER_FAULT 18004u
#define OAMR_FAULT_DRIVER_FEEDBACK_INVALID 18005u
#define OAMR_FAULT_SAFETY_INPUT_UNKNOWN 18010u
#define OAMR_FAULT_PNOZ_DIAGNOSTIC_NOT_ENABLED 18012u
#define OAMR_FAULT_TRANSPORT_FAILURE 18014u
#define OAMR_FAULT_FAULT_LIST_OVERFLOW 18015u
#define OAMR_FAULT_DRIVE_CONFIG_MISMATCH 18023u

/* BaseFault.severity, source, lifecycle. */
#define OAMR_SEVERITY_WARNING 1u
#define OAMR_SEVERITY_FAULT 2u
#define OAMR_SOURCE_COMMAND 1u
#define OAMR_SOURCE_HOST_LINK 2u
#define OAMR_SOURCE_MOTOR_DRIVER 3u
#define OAMR_SOURCE_SAFETY_INPUT 7u
#define OAMR_SOURCE_CONFIG 10u
#define OAMR_LIFECYCLE_ACTIVE 1u
#define OAMR_LIFECYCLE_LATCHED 2u

/* BaseStatus.state, operating_state, readiness, command_acceptance, host_link, applied_command_state, reset_cause. */
#define OAMR_STATE_INITIALIZING 1u
#define OAMR_STATE_READY 2u
#define OAMR_STATE_DEGRADED 3u
#define OAMR_STATE_FAULTED 4u
#define OAMR_OPERATING_STATE_LOCKED 1u
#define OAMR_OPERATING_STATE_RUN 2u
#define OAMR_COMMAND_ACCEPTANCE_REJECTING 1u
#define OAMR_COMMAND_ACCEPTANCE_ACCEPTING 2u
#define OAMR_HOST_LINK_OK 1u
#define OAMR_HOST_LINK_LOST 2u
#define OAMR_APPLIED_COMMAND_OK 1u
#define OAMR_APPLIED_COMMAND_TIMEOUT 2u
#define OAMR_APPLIED_COMMAND_INHIBITED 3u
#define OAMR_RECOVERY_NOT_REQUIRED 1u
#define OAMR_RECOVERY_REQUIRED 2u

/* BaseStatus.REASON_* bits of reason_mask. */
#define OAMR_REASON_PNOZ_DIAGNOSTIC_NOT_ENABLED 1u
#define OAMR_REASON_COMMS_LOST 4u
#define OAMR_REASON_INPUT_INVALID 16u
#define OAMR_REASON_DRIVE_FAULT 128u
#define OAMR_REASON_DRIVE_COMMS 256u
#define OAMR_REASON_DRIVE_CONFIG 512u

/* BaseSubsystemStatus.subsystem and state. */
#define OAMR_SUBSYSTEM_MOTOR_DRIVER 1u
#define OAMR_SUBSYSTEM_ENCODERS 2u
#define OAMR_SUBSYSTEM_STATE_ABSENT 1u
#define OAMR_SUBSYSTEM_STATE_STALE 2u
#define OAMR_SUBSYSTEM_STATE_DEGRADED 3u
#define OAMR_SUBSYSTEM_STATE_OK 4u

/* BaseMotionConstraint.type. */
#define OAMR_CONSTRAINT_SPEED_LIMIT 1u

typedef struct {
    uint16_t code;
    uint8_t severity;
    uint8_t source;
    uint8_t lifecycle;
    uint8_t condition_active; /* OBS_* */
    uint8_t recovery_required; /* OBS_* */
    bool inhibits_motion;
} oamr_base_fault_t;

typedef struct {
    uint8_t subsystem;
    uint8_t state;
    uint32_t data_age_ms;
    uint16_t fault_code;
} oamr_base_subsystem_t;

typedef struct {
    uint8_t type;
    float value;
    uint16_t reason;
} oamr_base_constraint_t;

/* What the firmware knows in one pass: the inputs of both messages. */
typedef struct {
    uint64_t now_us;
    uint32_t boot_id;
    oamr_motion_state_t sup_state;
    oamr_stop_cause_t stop_cause; /* the cause of the last stop (BOOT after reset) */
    bool drive_configured;        /* boot configuration finished, read-back matched, no fault */
    bool zlac_hb_alive;
    bool bus_ok;
    bool drive_fault;             /* the drive reports a fault (statusword, EMCY, fault code) */
    bool config_fault;            /* read-back mismatch, wrong data size, configuration failure */
    bool feedback_valid;          /* both wheels */
    float left_rpm;               /* measured wheel speeds, r/min, robot-forward positive; meaningful with feedback_valid */
    float right_rpm;
    uint32_t feedback_age_ms;     /* of the oldest wheel sample; 0 when not valid */
    bool host_alive;
    bool cmd_fresh;
    uint8_t y32;                  /* oamr_motion_y32_t: 0 unknown, 1 open, 2 closed */
    bool applied_valid;
    float applied_linear_mps;
    float applied_angular_rps;
    uint32_t reset_cause;         /* BaseStatus.RESET_CAUSE_* */
    uint32_t reset_flags_raw;
    float speed_limit_mps;        /* the speed ceiling in force */
    uint8_t lift_permit;          /* OBS_*: the lift permit of the permit producer (lane H); only used when lift_permit_max_age_ms is not 0 */
    uint16_t lift_permit_reason_code; /* LIFT_PERMIT_REASON_*: the reason byte of the permit frame (I8 Lift Permit design v0) */
    uint32_t lift_permit_max_age_ms;  /* 0: no permit producer reports (the placeholder below); not 0: the age bound of the report */
} oamr_base_obs_t;

typedef struct {
    uint16_t contract_version;
    uint32_t boot_id;
    uint32_t sequence;
    uint64_t monotonic_us;
    uint8_t powered_debug;       /* 0 unknown */
    uint8_t state;
    uint8_t operating_state;
    uint8_t readiness;           /* UNKNOWN: the readiness latch of E-01 is not implemented */
    uint8_t ui_stop_active;      /* OBS_UNKNOWN */
    uint8_t host_stop_active;    /* OBS_UNKNOWN */
    uint8_t command_acceptance;
    uint8_t recovery;
    uint16_t first_reason;
    uint32_t reason_mask;
    uint32_t session_epoch_counter;
    bool reboot_request_pending;
    uint8_t host_link;
    uint8_t applied_command_state;
    float applied_linear_x_mps;
    float applied_angular_z_radps;
    uint32_t applied_command_age_ms;
    uint8_t safety_ok;           /* the PNOZ s3 Y32 diagnostic: OBS_* */
    uint8_t base_estop_pressed;  /* OBS_UNKNOWN: no input */
    uint8_t reset_pressed;
    uint8_t reset_required;
    uint8_t charge_inhibit_active;
    uint8_t charger_fault;
    uint16_t safety_diagnosis;
    oamr_base_fault_t faults[OAMR_BASE_FAULT_MAX];
    uint32_t n_faults;
    bool fault_list_overflow;
    oamr_base_subsystem_t subsystems[OAMR_BASE_SUBSYSTEM_MAX];
    uint32_t n_subsystems;
    oamr_base_constraint_t constraints[OAMR_BASE_CONSTRAINT_MAX];
    uint32_t n_constraints;
    uint8_t reset_cause;
    uint32_t reset_flags_raw;
} oamr_base_status_t;

typedef struct {
    uint16_t contract_version;
    uint32_t boot_id;
    uint32_t sequence;
    uint64_t monotonic_us;
    uint8_t lift_permit;           /* OBS_YES / OBS_NO from the permit producer (obs->lift_permit_max_age_ms not 0), else OBS_UNKNOWN */
    uint16_t lift_permit_reason_code; /* LIFT_PERMIT_REASON_*: the reason of the permit frame; UNKNOWN (1) while there is no producer */
    uint32_t lift_permit_max_age_ms;  /* 0 is invalid in the contract: it is 0 only with no producer; with one it is never 0 (permit stale time + aux period) */
} oamr_base_aux_t;

/*
 * The boot identity (BaseStatus.boot_id: changes on every boot, never 0). The state lives in a RAM that survives a reset that keeps power (a no-init section; the board
 * supplies it): a valid state is a warm reset and the identity is the last one + 1; otherwise it is power-up and the identity is a hash of what the SRAM powered up with
 * (the board hands in 8 words of it), the unique device ID (3 words) and the reset flags. Power-up identities are 32-bit hashes: different with probability, not by proof.
 */
typedef struct {
    uint32_t magic;
    uint32_t counter;
    uint32_t check; /* ~counter */
} oamr_boot_id_state_t;

uint32_t oamr_boot_id_next(oamr_boot_id_state_t *state, const uint32_t sram_pattern[8], const uint32_t uid[3], uint32_t reset_flags);

/* The state that the fill keeps between passes (the first reason of a lock episode). */
typedef struct {
    uint16_t first_reason;
    bool episode_open;
} oamr_base_status_ctx_t;

void oamr_base_status_ctx_init(oamr_base_status_ctx_t *ctx);

/* Fills every field from the observations; sequence is set by the caller's pacer. */
void oamr_base_status_fill(oamr_base_status_ctx_t *ctx, const oamr_base_obs_t *obs, oamr_base_status_t *out);
void oamr_base_aux_fill(const oamr_base_obs_t *obs, oamr_base_aux_t *out);

/* Publication pacing: a message is due every period_us; the sequence is +1 per message, wraps, and the first message has sequence 1. */
typedef struct {
    uint64_t period_us;
    uint64_t last_us;
    uint32_t sequence;
    bool started;
} oamr_base_pacer_t;

void oamr_base_pacer_init(oamr_base_pacer_t *p, uint64_t period_us);
/* True once per period (and at the first call); the sequence of the message is then in *sequence. A clock that went back restarts the period. */
bool oamr_base_pacer_due(oamr_base_pacer_t *p, uint64_t now_us, uint32_t *sequence);

/*
 * base_stopped (PROVISIONAL pending B5; settings, not recorded values): both ABSOLUTE wheel speeds strictly below rpm_threshold, continuously for hold_us, from the
 * drive's velocity feedback. The first qualifying sample STARTS the hold, also at time zero (the start is a flag, not the value 0). Invalid or stale feedback, a
 * non-finite speed, a clock that went back, or boot is UNKNOWN (never stopped); valid but moving, or still qualifying, is NO; the hold done is YES
 * (oamr_base_stopped_obs). One rule for the stop, the status and the lift permit.
 */
typedef struct {
    float rpm_threshold;
    uint64_t hold_us;
    uint64_t below_since_us; /* the time of the first qualifying sample, meaningful only while qualifying */
    bool qualifying;         /* both wheels are below the threshold and the hold has started */
    bool known;              /* the last sample was valid feedback */
    bool stopped;
} oamr_base_stopped_t;

void oamr_base_stopped_init(oamr_base_stopped_t *s, float rpm_threshold, uint64_t hold_us);
bool oamr_base_stopped_update(oamr_base_stopped_t *s, uint64_t now_us, bool valid, float left_rpm, float right_rpm);
/* OAMR_OBS_UNKNOWN (no valid feedback, boot), OAMR_OBS_NO (moving or the hold has not run out) or OAMR_OBS_YES. */
uint32_t oamr_base_stopped_obs(const oamr_base_stopped_t *s);
/* A clock discontinuity: the start of the hold and the last answer prove nothing; UNKNOWN until a new valid sample. */
void oamr_base_stopped_reset(oamr_base_stopped_t *s);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_BASE_STATUS_H */

/* SPDX-License-Identifier: MIT */
/*
 * I8 base status and aux status (openamr_base_msgs BaseStatus and
 * BaseAuxStatus, interfaces #30 and #38, I8 rev 4, CONTRACT_VERSION 1) as
 * plain C records, filled from the firmware's own state. No ROS types: the
 * micro-ROS publisher copies these records field by field, and the host
 * tests check the mapping without micro-ROS.
 *
 * Rule: anything this firmware does not observe is UNKNOWN (0), never NO
 * or OK. PR 1 has no safety inputs, no BMS and no permit producer: those
 * fields stay UNKNOWN, and operating_state stays LOCKED (no motion in PR 1).
 */
#ifndef OAMR_BASE_STATUS_H
#define OAMR_BASE_STATUS_H

#include "oamr/drive_control.h"
#include "oamr/lift_link.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_BS_CONTRACT_VERSION 1u
#define OAMR_BS_MAX_FAULTS 16u
#define OAMR_BS_MAX_SUBSYSTEMS 16u

/* Values copied from the .msg constants (interfaces 04981e82). */
#define OAMR_BS_OBS_UNKNOWN 0u
#define OAMR_BS_OBS_NO 1u
#define OAMR_BS_OBS_YES 2u

#define OAMR_BS_STATE_UNKNOWN 0u
#define OAMR_BS_STATE_INITIALIZING 1u
#define OAMR_BS_STATE_READY 2u
#define OAMR_BS_STATE_DEGRADED 3u
#define OAMR_BS_STATE_FAULTED 4u

#define OAMR_BS_OPERATING_LOCKED 1u
#define OAMR_BS_READINESS_UNKNOWN 0u
#define OAMR_BS_ACCEPTANCE_REJECTING 1u
#define OAMR_BS_RECOVERY_UNKNOWN 0u
#define OAMR_BS_POWERED_DEBUG_DISABLED 1u

#define OAMR_BS_HOST_LINK_UNKNOWN 0u
#define OAMR_BS_HOST_LINK_OK 1u
#define OAMR_BS_HOST_LINK_LOST 2u

#define OAMR_BS_APPLIED_UNKNOWN 0u
#define OAMR_BS_APPLIED_OK 1u
#define OAMR_BS_APPLIED_TIMEOUT 2u
#define OAMR_BS_APPLIED_INHIBITED 3u

#define OAMR_BS_RESET_UNKNOWN 0u
#define OAMR_BS_RESET_POWER_ON 1u
#define OAMR_BS_RESET_BROWNOUT 2u
#define OAMR_BS_RESET_WATCHDOG 3u
#define OAMR_BS_RESET_SOFTWARE 4u
#define OAMR_BS_RESET_PIN 5u

#define OAMR_BS_REASON_DRIVE_FAULT 128u
#define OAMR_BS_REASON_DRIVE_COMMS 256u
#define OAMR_BS_REASON_DRIVE_CONFIG 512u

/* BaseFault codes (fault group 18001). */
#define OAMR_BS_FAULT_COMMAND_TIMEOUT 18001u
#define OAMR_BS_FAULT_HOST_LINK_LOST 18002u
#define OAMR_BS_FAULT_DRIVER_COMM_LOST 18003u
#define OAMR_BS_FAULT_DRIVER_FAULT 18004u
#define OAMR_BS_FAULT_DRIVER_FEEDBACK_INVALID 18005u
#define OAMR_BS_FAULT_ENCODER_ODOMETRY 18006u
#define OAMR_BS_FAULT_IMU 18007u
#define OAMR_BS_FAULT_SAFETY_INPUT_UNKNOWN 18010u
#define OAMR_BS_FAULT_TRANSPORT_FAILURE 18014u
#define OAMR_BS_FAULT_LIST_OVERFLOW 18015u
#define OAMR_BS_FAULT_DRIVE_CONFIG_MISMATCH 18023u

#define OAMR_BS_SEVERITY_WARNING 1u
#define OAMR_BS_SEVERITY_FAULT 2u

#define OAMR_BS_SOURCE_COMMAND 1u
#define OAMR_BS_SOURCE_HOST_LINK 2u
#define OAMR_BS_SOURCE_MOTOR_DRIVER 3u
#define OAMR_BS_SOURCE_ENCODER 4u
#define OAMR_BS_SOURCE_IMU 5u
#define OAMR_BS_SOURCE_SAFETY_INPUT 7u
#define OAMR_BS_SOURCE_RANGE_SENSOR 8u
#define OAMR_BS_SOURCE_LIFT 9u
#define OAMR_BS_SOURCE_CONFIG 10u

#define OAMR_BS_LIFECYCLE_ACTIVE 1u

#define OAMR_BS_SUB_MOTOR_DRIVER 1u
#define OAMR_BS_SUB_ENCODERS 2u
#define OAMR_BS_SUB_IMU 3u
#define OAMR_BS_SUB_BMS 4u
#define OAMR_BS_SUB_RANGE_FRONT_LEFT 5u
#define OAMR_BS_SUB_RANGE_FRONT_RIGHT 6u
#define OAMR_BS_SUB_RANGE_REAR_LEFT 7u
#define OAMR_BS_SUB_RANGE_REAR_RIGHT 8u
#define OAMR_BS_SUB_CLIFF_FRONT 9u
#define OAMR_BS_SUB_CLIFF_REAR 10u
#define OAMR_BS_SUB_LIFT_NODE_LINK 11u

#define OAMR_BS_SUBSTATE_UNKNOWN 0u
#define OAMR_BS_SUBSTATE_ABSENT 1u
#define OAMR_BS_SUBSTATE_STALE 2u
#define OAMR_BS_SUBSTATE_DEGRADED 3u
#define OAMR_BS_SUBSTATE_OK 4u

#define OAMR_BS_LIFT_LINK_UNKNOWN 0u
#define OAMR_BS_LIFT_LINK_OK 1u
#define OAMR_BS_LIFT_LINK_LOST 2u
#define OAMR_BS_LIFT_MOTION_UNKNOWN 0u
#define OAMR_BS_LIFT_MOTION_STOPPED 1u
#define OAMR_BS_LIFT_MOTION_UP 2u
#define OAMR_BS_LIFT_MOTION_DOWN 3u
#define OAMR_BS_STOP_UNKNOWN 0u
#define OAMR_BS_STOP_NONE 1u
#define OAMR_BS_STOP_L1000 2u
#define OAMR_BS_HEAD_LIGHT_UNKNOWN 0u
#define OAMR_BS_HEAD_LIGHT_OFF 1u
#define OAMR_BS_HEAD_LIGHT_ON 2u

/* Sensor health as seen by the board adapters. */
typedef enum {
    OAMR_BS_INPUT_ABSENT = 0, /* not configured or never initialised */
    OAMR_BS_INPUT_NO_DATA,    /* configured, nothing received yet */
    OAMR_BS_INPUT_FRESH,
    OAMR_BS_INPUT_STALE,
    OAMR_BS_INPUT_FAULT       /* bus or parse failure */
} oamr_bs_input_t;

typedef struct {
    oamr_bs_input_t state;
    uint64_t age_us;
} oamr_bs_sensor_t;

/* Reset cause as decoded by firmware/diagnostics reset_cause (bit mask). */
typedef struct {
    uint32_t causes;
    uint32_t raw_flags;
} oamr_bs_reset_t;

typedef struct {
    bool host_link_known;
    bool host_link_ok;
} oamr_bs_host_t;

typedef struct {
    uint64_t now_us;
    const oamr_drive_status_t *drive; /* NULL = drive not built in */
    oamr_bs_host_t host;
    oamr_bs_sensor_t imu;
    oamr_bs_sensor_t range[4]; /* FL, FR, RL, RR */
    oamr_bs_sensor_t cliff[2]; /* front, rear */
    oamr_bs_reset_t reset;
    const oamr_lift_link_t *lift; /* NULL = lift monitor not built */
    /* Command freshness limit used only to label applied_command_state; the
     * motion decision stays in the drive core and lane H hooks. */
    uint32_t command_timeout_ms;
} oamr_bs_inputs_t;

typedef struct {
    uint16_t code;
    uint8_t severity;
    uint8_t source;
    uint8_t lifecycle;
    uint8_t condition_active;
    uint8_t recovery_required;
    bool inhibits_motion;
} oamr_bs_fault_t;

typedef struct {
    uint8_t subsystem;
    uint8_t state;
    uint64_t data_age_us;
    uint16_t fault_code;
} oamr_bs_subsystem_t;

typedef struct {
    uint16_t contract_version;
    uint32_t boot_id;
    uint32_t sequence;
    uint64_t monotonic_us;
    uint8_t powered_debug;
    uint8_t state;
    uint8_t operating_state;
    uint8_t readiness;
    uint8_t ui_stop_active;
    uint8_t host_stop_active;
    uint8_t command_acceptance;
    uint8_t recovery;
    uint16_t first_reason;
    uint32_t reason_mask;
    uint8_t host_link;
    uint8_t applied_command_state;
    float applied_linear_x_mps;
    float applied_angular_z_radps;
    uint64_t applied_command_age_us;
    uint8_t safety_ok;
    uint8_t base_estop_pressed;
    uint8_t reset_pressed;
    uint8_t reset_required;
    uint8_t charge_inhibit_active;
    uint8_t charger_fault;
    uint8_t fault_count;
    oamr_bs_fault_t faults[OAMR_BS_MAX_FAULTS];
    bool fault_list_overflow;
    uint8_t subsystem_count;
    oamr_bs_subsystem_t subsystems[OAMR_BS_MAX_SUBSYSTEMS];
    uint8_t reset_cause;
    uint32_t reset_flags_raw;
} oamr_bs_status_t;

typedef struct {
    uint16_t contract_version;
    uint32_t boot_id;
    uint32_t sequence;
    uint64_t monotonic_us;
    uint8_t lift_permit;
    uint16_t lift_permit_reason_code;
    uint8_t lift_link;
    float lift_declared_position_m;
    uint8_t lift_declared_position_valid;
    uint8_t lift_measured_position_valid;
    uint8_t lift_homing_state;
    uint8_t lift_motion;
    float lift_motor_current_a;
    uint8_t lift_target_stop;
    uint8_t lift_at_stop;
    uint8_t lift_stop_sensor[3];
    uint32_t lift_raw_device_fault_code;
    uint8_t head_light_state;
    uint8_t getac_power_good;
    uint8_t second_estop;
} oamr_bs_aux_t;

typedef struct {
    uint32_t boot_id;
    uint32_t status_sequence;
    uint32_t aux_sequence;
} oamr_bs_builder_t;

void oamr_bs_builder_init(oamr_bs_builder_t *builder, uint32_t boot_id);
/* Fill one BaseStatus record; increments the status sequence. */
void oamr_bs_build_status(oamr_bs_builder_t *builder, const oamr_bs_inputs_t *in,
                          oamr_bs_status_t *out);
/* Fill one BaseAuxStatus record from the lift link; increments the aux
 * sequence. link may be NULL (lift monitor not built): all UNKNOWN. */
void oamr_bs_build_aux(oamr_bs_builder_t *builder, const oamr_lift_link_t *link,
                       uint64_t now_us, oamr_bs_aux_t *out);
/* Map firmware/diagnostics reset cause bits to RESET_CAUSE_*. */
uint8_t oamr_bs_reset_cause(uint32_t causes);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_BASE_STATUS_H */

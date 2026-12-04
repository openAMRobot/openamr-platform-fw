/* SPDX-License-Identifier: MIT */
#include "oamr/base_status.h"
#include "oamr/lift_aux.h"

#include "oamr/drive_safety_hooks.h"
#include "oamr/reset_cause.h"

#include <string.h>

void oamr_bs_builder_init(oamr_bs_builder_t *builder, uint32_t boot_id)
{
    if (builder == NULL) {
        return;
    }
    builder->boot_id = boot_id;
    builder->status_sequence = 0u;
    builder->aux_sequence = 0u;
}

uint8_t oamr_bs_reset_cause(uint32_t causes)
{
    /* Most specific first: a brown-out or watchdog reset also sets PIN. */
    if ((causes & (uint32_t)OAMR_RESET_CAUSE_BOR) != 0u) {
        return (causes & (uint32_t)OAMR_RESET_CAUSE_POWER_ON) != 0u ? OAMR_BS_RESET_POWER_ON
                                                                     : OAMR_BS_RESET_BROWNOUT;
    }
    if ((causes & (uint32_t)OAMR_RESET_CAUSE_POWER_ON) != 0u) {
        return OAMR_BS_RESET_POWER_ON;
    }
    if ((causes & ((uint32_t)OAMR_RESET_CAUSE_IWDG | (uint32_t)OAMR_RESET_CAUSE_WWDG)) != 0u) {
        return OAMR_BS_RESET_WATCHDOG;
    }
    if ((causes & (uint32_t)OAMR_RESET_CAUSE_SOFTWARE) != 0u) {
        return OAMR_BS_RESET_SOFTWARE;
    }
    if ((causes & (uint32_t)OAMR_RESET_CAUSE_PIN) != 0u) {
        return OAMR_BS_RESET_PIN;
    }
    return OAMR_BS_RESET_UNKNOWN;
}

static void add_fault(oamr_bs_status_t *out, uint16_t code, uint8_t severity, uint8_t source,
                      bool inhibits)
{
    oamr_bs_fault_t *f;
    if (out->fault_count >= OAMR_BS_MAX_FAULTS) {
        out->fault_list_overflow = true;
        return;
    }
    f = &out->faults[out->fault_count];
    f->code = code;
    f->severity = severity;
    f->source = source;
    f->lifecycle = OAMR_BS_LIFECYCLE_ACTIVE;
    f->condition_active = OAMR_BS_OBS_YES;
    f->recovery_required = OAMR_BS_OBS_UNKNOWN;
    f->inhibits_motion = inhibits;
    out->fault_count++;
    if (out->first_reason == 0u) {
        out->first_reason = code;
    }
}

static void add_subsystem(oamr_bs_status_t *out, uint8_t id, uint8_t state, uint64_t age_us,
                          uint16_t fault_code)
{
    oamr_bs_subsystem_t *s;
    if (out->subsystem_count >= OAMR_BS_MAX_SUBSYSTEMS) {
        return;
    }
    s = &out->subsystems[out->subsystem_count];
    s->subsystem = id;
    s->state = state;
    /* data_age is 0 when ABSENT or UNKNOWN (BaseSubsystemStatus). */
    s->data_age_us = ((state == OAMR_BS_SUBSTATE_ABSENT) || (state == OAMR_BS_SUBSTATE_UNKNOWN))
                         ? 0u
                         : age_us;
    /* fault_code is NONE exactly when the state is OK. */
    s->fault_code = (state == OAMR_BS_SUBSTATE_OK) ? 0u : fault_code;
    out->subsystem_count++;
}

static uint8_t sensor_state(const oamr_bs_sensor_t *s)
{
    switch (s->state) {
    case OAMR_BS_INPUT_FRESH:
        return OAMR_BS_SUBSTATE_OK;
    case OAMR_BS_INPUT_STALE:
        return OAMR_BS_SUBSTATE_STALE;
    case OAMR_BS_INPUT_FAULT:
        return OAMR_BS_SUBSTATE_DEGRADED;
    case OAMR_BS_INPUT_NO_DATA:
        return OAMR_BS_SUBSTATE_UNKNOWN;
    case OAMR_BS_INPUT_ABSENT:
    default:
        return OAMR_BS_SUBSTATE_ABSENT;
    }
}

static void drive_section(const oamr_bs_inputs_t *in, oamr_bs_status_t *out)
{
    const oamr_drive_status_t *d = in->drive;
    const oamr_drive_backend_state_t *b;
    uint8_t driver_state;
    uint16_t driver_code = OAMR_BS_FAULT_DRIVER_COMM_LOST;

    if (d == NULL) {
        add_subsystem(out, OAMR_BS_SUB_MOTOR_DRIVER, OAMR_BS_SUBSTATE_ABSENT, 0u, 0u);
        add_subsystem(out, OAMR_BS_SUB_ENCODERS, OAMR_BS_SUBSTATE_ABSENT, 0u, 0u);
        out->applied_command_state = OAMR_BS_APPLIED_UNKNOWN;
        return;
    }
    b = &d->backend;

    /* Faults are raised only on evidence. A drive that has not answered yet
     * (readback RUNNING, statusword unknown) is COMM_LOST at most, not a
     * config mismatch or a drive fault. */
    if ((d->mismatch != OAMR_DRIVE_MISMATCH_NONE) ||
        ((d->inhibit & (OAMR_DRIVE_INHIBIT_PROFILE | OAMR_DRIVE_INHIBIT_CONFIG)) != 0u) ||
        (b->readback == OAMR_DRIVE_READBACK_MISMATCH)) {
        out->reason_mask |= OAMR_BS_REASON_DRIVE_CONFIG;
        add_fault(out, OAMR_BS_FAULT_DRIVE_CONFIG_MISMATCH, OAMR_BS_SEVERITY_FAULT,
                  OAMR_BS_SOURCE_CONFIG, true);
        driver_code = OAMR_BS_FAULT_DRIVE_CONFIG_MISMATCH;
    }
    if ((d->inhibit & (OAMR_DRIVE_INHIBIT_HEARTBEAT | OAMR_DRIVE_INHIBIT_BUS)) != 0u) {
        out->reason_mask |= OAMR_BS_REASON_DRIVE_COMMS;
        add_fault(out, OAMR_BS_FAULT_DRIVER_COMM_LOST, OAMR_BS_SEVERITY_FAULT,
                  OAMR_BS_SOURCE_MOTOR_DRIVER, true);
        driver_code = OAMR_BS_FAULT_DRIVER_COMM_LOST;
    }
    if (b->emcy_active || (b->statusword_valid && ((b->statusword & 0x0008u) != 0u))) {
        out->reason_mask |= OAMR_BS_REASON_DRIVE_FAULT;
        add_fault(out, OAMR_BS_FAULT_DRIVER_FAULT, OAMR_BS_SEVERITY_FAULT,
                  OAMR_BS_SOURCE_MOTOR_DRIVER, true);
        driver_code = OAMR_BS_FAULT_DRIVER_FAULT;
    }
    if (b->heartbeat_alive && ((d->inhibit & OAMR_DRIVE_INHIBIT_FEEDBACK) != 0u)) {
        add_fault(out, OAMR_BS_FAULT_DRIVER_FEEDBACK_INVALID, OAMR_BS_SEVERITY_FAULT,
                  OAMR_BS_SOURCE_ENCODER, true);
    }

    if (b->heartbeat_alive && !b->bus_off && !b->emcy_active &&
        (d->inhibit & OAMR_DRIVE_INHIBIT_BUS) == 0u &&
        (d->mismatch == OAMR_DRIVE_MISMATCH_NONE) &&
        (b->readback == OAMR_DRIVE_READBACK_MATCH)) {
        driver_state = OAMR_BS_SUBSTATE_OK;
    } else if (b->heartbeat_alive) {
        driver_state = OAMR_BS_SUBSTATE_DEGRADED;
    } else if (b->heartbeat_age_us == UINT64_MAX) {
        driver_state = OAMR_BS_SUBSTATE_UNKNOWN;
    } else {
        driver_state = OAMR_BS_SUBSTATE_STALE;
    }
    add_subsystem(out, OAMR_BS_SUB_MOTOR_DRIVER, driver_state, b->heartbeat_age_us, driver_code);

    if (b->left.valid && b->right.valid) {
        uint64_t age = b->left.age_us > b->right.age_us ? b->left.age_us : b->right.age_us;
        add_subsystem(out, OAMR_BS_SUB_ENCODERS, OAMR_BS_SUBSTATE_OK, age, 0u);
    } else if ((b->left.age_us == UINT64_MAX) || (b->right.age_us == UINT64_MAX)) {
        add_subsystem(out, OAMR_BS_SUB_ENCODERS, OAMR_BS_SUBSTATE_UNKNOWN, 0u,
                      OAMR_BS_FAULT_DRIVER_FEEDBACK_INVALID);
    } else {
        uint64_t age = b->left.age_us > b->right.age_us ? b->left.age_us : b->right.age_us;
        add_subsystem(out, OAMR_BS_SUB_ENCODERS, OAMR_BS_SUBSTATE_STALE, age,
                      OAMR_BS_FAULT_DRIVER_FEEDBACK_INVALID);
    }

    /* Applied command: what went to the backend this tick (zero if disabled). */
    out->applied_linear_x_mps = 0.0f;
    out->applied_angular_z_radps = 0.0f;
    if (d->state == OAMR_DRIVE_STATE_TARGETS_PASSED) {
        out->applied_command_state = OAMR_BS_APPLIED_OK;
        out->applied_linear_x_mps = d->limited.linear_mps;
        out->applied_angular_z_radps = d->limited.angular_rps;
    } else if (d->command_us == 0u) {
        out->applied_command_state = OAMR_BS_APPLIED_UNKNOWN;
    } else if ((in->command_timeout_ms != 0u) && (in->now_us >= d->command_us) &&
               ((in->now_us - d->command_us) > ((uint64_t)in->command_timeout_ms * 1000u))) {
        out->applied_command_state = OAMR_BS_APPLIED_TIMEOUT;
        add_fault(out, OAMR_BS_FAULT_COMMAND_TIMEOUT, OAMR_BS_SEVERITY_WARNING,
                  OAMR_BS_SOURCE_COMMAND, true);
    } else {
        out->applied_command_state = OAMR_BS_APPLIED_INHIBITED;
    }
    if ((d->command_us != 0u) && (in->now_us >= d->command_us)) {
        out->applied_command_age_us = in->now_us - d->command_us;
    }
}

static void sensor_section(const oamr_bs_inputs_t *in, oamr_bs_status_t *out)
{
    static const uint8_t range_ids[4] = {OAMR_BS_SUB_RANGE_FRONT_LEFT,
                                         OAMR_BS_SUB_RANGE_FRONT_RIGHT,
                                         OAMR_BS_SUB_RANGE_REAR_LEFT, OAMR_BS_SUB_RANGE_REAR_RIGHT};
    static const uint8_t cliff_ids[2] = {OAMR_BS_SUB_CLIFF_FRONT, OAMR_BS_SUB_CLIFF_REAR};
    uint8_t i;
    uint8_t st;

    st = sensor_state(&in->imu);
    add_subsystem(out, OAMR_BS_SUB_IMU, st, in->imu.age_us, OAMR_BS_FAULT_IMU);
    if ((st == OAMR_BS_SUBSTATE_STALE) || (st == OAMR_BS_SUBSTATE_DEGRADED)) {
        add_fault(out, OAMR_BS_FAULT_IMU, OAMR_BS_SEVERITY_WARNING, OAMR_BS_SOURCE_IMU, false);
    }
    for (i = 0u; i < 4u; ++i) {
        /* No dedicated range fault code in I8 yet: TRANSPORT_FAILURE marks a
         * stale or failed range input in the subsystem entry only. */
        add_subsystem(out, range_ids[i], sensor_state(&in->range[i]), in->range[i].age_us,
                      OAMR_BS_FAULT_TRANSPORT_FAILURE);
    }
    for (i = 0u; i < 2u; ++i) {
        add_subsystem(out, cliff_ids[i], sensor_state(&in->cliff[i]), in->cliff[i].age_us,
                      OAMR_BS_FAULT_TRANSPORT_FAILURE);
    }
    if ((in->lift == NULL) || !in->lift->configured) {
        add_subsystem(out, OAMR_BS_SUB_LIFT_NODE_LINK, OAMR_BS_SUBSTATE_ABSENT, 0u, 0u);
    } else {
        uint64_t age = (in->now_us >= in->lift->last_heartbeat_us)
                           ? (in->now_us - in->lift->last_heartbeat_us)
                           : 0u;
        uint8_t ls = (in->lift->link == OAMR_LIFT_LINK_OK)     ? OAMR_BS_SUBSTATE_OK
                     : (in->lift->link == OAMR_LIFT_LINK_LOST) ? OAMR_BS_SUBSTATE_STALE
                                                               : OAMR_BS_SUBSTATE_UNKNOWN;
        if ((ls == OAMR_BS_SUBSTATE_OK) && !oamr_lift_link_status_usable(in->lift)) {
            ls = OAMR_BS_SUBSTATE_DEGRADED;
        }
        /* No lift-link code in the 18001 group yet: TRANSPORT_FAILURE. */
        add_subsystem(out, OAMR_BS_SUB_LIFT_NODE_LINK, ls, age, OAMR_BS_FAULT_TRANSPORT_FAILURE);
    }
    /* BMS is next cycle: no code, reported ABSENT. */
    add_subsystem(out, OAMR_BS_SUB_BMS, OAMR_BS_SUBSTATE_ABSENT, 0u, 0u);
}

void oamr_bs_build_status(oamr_bs_builder_t *builder, const oamr_bs_inputs_t *in,
                          oamr_bs_status_t *out)
{
    uint8_t i;
    bool any_fault = false;
    bool any_warning = false;

    if ((builder == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }
    (void)memset(out, 0, sizeof(*out));
    out->contract_version = OAMR_BS_CONTRACT_VERSION;
    out->boot_id = builder->boot_id;
    out->sequence = builder->status_sequence;
    builder->status_sequence++;
    out->monotonic_us = in->now_us;
    out->powered_debug = OAMR_BS_POWERED_DEBUG_DISABLED;
    /* PR 1: no safety path. The base is LOCKED and rejects motion until the
     * lane H state machine (PR 2) owns these fields. */
    out->operating_state = OAMR_BS_OPERATING_LOCKED;
    out->readiness = OAMR_BS_READINESS_UNKNOWN;
    out->command_acceptance = OAMR_BS_ACCEPTANCE_REJECTING;
    out->recovery = OAMR_BS_RECOVERY_UNKNOWN;
    /* safety_ok, E-stop, reset, charge fields: not read in PR 1, UNKNOWN. */

    if (!in->host.host_link_known) {
        out->host_link = OAMR_BS_HOST_LINK_UNKNOWN;
    } else if (in->host.host_link_ok) {
        out->host_link = OAMR_BS_HOST_LINK_OK;
    } else {
        out->host_link = OAMR_BS_HOST_LINK_LOST;
        add_fault(out, OAMR_BS_FAULT_HOST_LINK_LOST, OAMR_BS_SEVERITY_FAULT,
                  OAMR_BS_SOURCE_HOST_LINK, true);
    }

    drive_section(in, out);
    sensor_section(in, out);

    out->reset_cause = oamr_bs_reset_cause(in->reset.causes);
    out->reset_flags_raw = in->reset.raw_flags;

    for (i = 0u; i < out->fault_count; ++i) {
        if (out->faults[i].severity == OAMR_BS_SEVERITY_FAULT) {
            any_fault = true;
        } else {
            any_warning = true;
        }
    }
    if (out->fault_list_overflow) {
        /* Last slot carries the overflow marker. */
        out->faults[OAMR_BS_MAX_FAULTS - 1u].code = OAMR_BS_FAULT_LIST_OVERFLOW;
        out->faults[OAMR_BS_MAX_FAULTS - 1u].severity = OAMR_BS_SEVERITY_WARNING;
        out->faults[OAMR_BS_MAX_FAULTS - 1u].source = 0u;
    }
    if (any_fault) {
        out->state = OAMR_BS_STATE_FAULTED;
    } else if (any_warning) {
        out->state = OAMR_BS_STATE_DEGRADED;
    } else if (in->drive == NULL) {
        out->state = OAMR_BS_STATE_INITIALIZING;
    } else {
        out->state = OAMR_BS_STATE_READY;
    }
}

static uint8_t obs(bool known, bool value)
{
    if (!known) {
        return OAMR_BS_OBS_UNKNOWN;
    }
    return value ? OAMR_BS_OBS_YES : OAMR_BS_OBS_NO;
}

void oamr_bs_build_aux(oamr_bs_builder_t *builder, const oamr_lift_link_t *link,
                       uint64_t now_us, oamr_bs_aux_t *out)
{
    bool st_ok;
    bool st2_ok;
    uint8_t i;

    if ((builder == NULL) || (out == NULL)) {
        return;
    }
    (void)memset(out, 0, sizeof(*out));
    out->contract_version = OAMR_BS_CONTRACT_VERSION;
    out->boot_id = builder->boot_id;
    out->sequence = builder->aux_sequence;
    builder->aux_sequence++;
    out->monotonic_us = now_us;
    /* The permit producer is lane H (PR 2). Boot state of the permit is NO;
     * reason UNKNOWN (1) because no producer runs in this build. */
    out->lift_permit = OAMR_BS_OBS_NO;
    out->lift_permit_reason_code = 1u;
    /* No independent lift measurement exists on this robot yet. */
    out->lift_measured_position_valid = OAMR_BS_OBS_UNKNOWN;

    if ((link == NULL) || !link->configured) {
        out->lift_link = OAMR_BS_LIFT_LINK_UNKNOWN;
        return;
    }
    out->lift_link = (link->link == OAMR_LIFT_LINK_OK)     ? OAMR_BS_LIFT_LINK_OK
                     : (link->link == OAMR_LIFT_LINK_LOST) ? OAMR_BS_LIFT_LINK_LOST
                                                           : OAMR_BS_LIFT_LINK_UNKNOWN;
    st_ok = oamr_lift_link_status_usable(link);
    st2_ok = st_ok && link->status2_valid;

    if (st_ok) {
        const oamr_lift_status_t *s = &link->status;
        bool pos_valid = ((s->flags & OAMR_LIFT_FLAG_POSITION_VALID) != 0u) &&
                         (s->position_raw != OAMR_LIFT_POSITION_UNKNOWN);
        out->lift_declared_position_valid = pos_valid ? OAMR_BS_OBS_YES : OAMR_BS_OBS_NO;
        out->lift_declared_position_m = pos_valid ? (float)s->position_raw * 0.0001f : 0.0f;
        out->lift_at_stop = obs(true, (s->flags & OAMR_LIFT_FLAG_AT_STOP) != 0u);
        if ((s->flags & OAMR_LIFT_FLAG_MOVING) == 0u) {
            out->lift_motion = OAMR_BS_LIFT_MOTION_STOPPED;
        } else if (st2_ok && (link->status2.velocity_raw > 0)) {
            out->lift_motion = OAMR_BS_LIFT_MOTION_UP;
        } else if (st2_ok && (link->status2.velocity_raw < 0)) {
            out->lift_motion = OAMR_BS_LIFT_MOTION_DOWN;
        } else {
            out->lift_motion = OAMR_BS_LIFT_MOTION_UNKNOWN;
        }
    }
    if (st2_ok) {
        const oamr_lift_status2_t *s2 = &link->status2;
        out->lift_motor_current_a = (float)s2->motor_current_ma * 0.001f;
        out->lift_target_stop = (s2->target_stop_id == OAMR_LIFT_STOP_NONE)
                                    ? OAMR_BS_STOP_NONE
                                    : (uint8_t)(OAMR_BS_STOP_L1000 + s2->target_stop_id);
        for (i = 0u; i < 3u; ++i) {
            out->lift_stop_sensor[i] = obs(true, (s2->inputs & (uint8_t)(1u << i)) != 0u);
        }
        out->lift_raw_device_fault_code =
            (uint32_t)s2->faults_f01_f08 |
            (((uint32_t)s2->aux_flags & OAMR_LIFT_AUX_F09) != 0u ? 0x100u : 0u);
        if (now_us >= link->status2_us &&
            now_us - link->status2_us <= OAMR_LIFT_AUX_STATUS_MAX_AGE_US) {
            out->head_light_state = ((s2->aux_flags & OAMR_LIFT_AUX_HEAD_LIGHT_ON) != 0u)
                                        ? OAMR_BS_HEAD_LIGHT_ON
                                        : OAMR_BS_HEAD_LIGHT_OFF;
        }
        /* TPDO2 bit 3: second E-stop spare NO contact closed = pressed.
         * UNKNOWN while the link is not OK (BaseAuxStatus rule). */
        out->second_estop = ((s2->inputs & 0x08u) != 0u) ? 2u : 1u;
        /* getac_power_good stays UNKNOWN: TPDO2 reports the enable output,
         * not a power-good sense. */
    }
}

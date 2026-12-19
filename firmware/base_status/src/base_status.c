/* SPDX-License-Identifier: MIT */
#include "oamr/base_status.h"

#include <math.h>
#include <string.h>

void oamr_base_status_ctx_init(oamr_base_status_ctx_t *ctx)
{
    if (ctx != NULL) {
        (void)memset(ctx, 0, sizeof(*ctx));
    }
}

static void add_fault(oamr_base_status_t *out, uint16_t code, uint8_t severity, uint8_t source, uint8_t lifecycle, bool inhibits, uint32_t reason)
{
    if (out->n_faults >= OAMR_BASE_FAULT_MAX) {
        out->fault_list_overflow = true;
        return;
    }
    out->faults[out->n_faults].code = code;
    out->faults[out->n_faults].severity = severity;
    out->faults[out->n_faults].source = source;
    out->faults[out->n_faults].lifecycle = lifecycle;
    out->faults[out->n_faults].condition_active = (uint8_t)OAMR_OBS_YES;
    out->faults[out->n_faults].recovery_required = (uint8_t)(lifecycle == OAMR_LIFECYCLE_LATCHED ? OAMR_OBS_YES : OAMR_OBS_NO);
    out->faults[out->n_faults].inhibits_motion = inhibits;
    out->n_faults++;
    out->reason_mask |= reason;
}

void oamr_base_status_fill(oamr_base_status_ctx_t *ctx, const oamr_base_obs_t *obs, oamr_base_status_t *out)
{
    bool any_fault_severity = false;
    bool any_warning = false;
    uint32_t i;

    if (ctx == NULL || obs == NULL || out == NULL) {
        return;
    }
    {
        const uint32_t seq = out->sequence; /* the caller's pacer owns it */
        (void)memset(out, 0, sizeof(*out));
        out->sequence = seq;
    }
    out->contract_version = (uint16_t)OAMR_BASE_CONTRACT_VERSION;
    out->boot_id = obs->boot_id;
    out->monotonic_us = obs->now_us;

    /* Faults: what is wrong now, in the order of the importance to motion. */
    if (obs->y32 == (uint8_t)OAMR_Y32_STATE_OPEN) {
        add_fault(out, OAMR_FAULT_PNOZ_DIAGNOSTIC_NOT_ENABLED, OAMR_SEVERITY_FAULT, OAMR_SOURCE_SAFETY_INPUT, OAMR_LIFECYCLE_ACTIVE, true,
                  OAMR_REASON_PNOZ_DIAGNOSTIC_NOT_ENABLED);
    } else if (obs->y32 == (uint8_t)OAMR_Y32_STATE_UNKNOWN) {
        add_fault(out, OAMR_FAULT_SAFETY_INPUT_UNKNOWN, OAMR_SEVERITY_FAULT, OAMR_SOURCE_SAFETY_INPUT, OAMR_LIFECYCLE_ACTIVE, true, OAMR_REASON_INPUT_INVALID);
    }
    if (obs->drive_fault) {
        add_fault(out, OAMR_FAULT_DRIVER_FAULT, OAMR_SEVERITY_FAULT, OAMR_SOURCE_MOTOR_DRIVER, OAMR_LIFECYCLE_LATCHED, true, OAMR_REASON_DRIVE_FAULT);
    }
    if (obs->config_fault) {
        add_fault(out, OAMR_FAULT_DRIVE_CONFIG_MISMATCH, OAMR_SEVERITY_FAULT, OAMR_SOURCE_CONFIG, OAMR_LIFECYCLE_LATCHED, true, OAMR_REASON_DRIVE_CONFIG);
    }
    if (!obs->zlac_hb_alive && obs->drive_configured) {
        add_fault(out, OAMR_FAULT_DRIVER_COMM_LOST, OAMR_SEVERITY_FAULT, OAMR_SOURCE_MOTOR_DRIVER, OAMR_LIFECYCLE_LATCHED, true, OAMR_REASON_DRIVE_COMMS);
    } else if (!obs->bus_ok) {
        add_fault(out, OAMR_FAULT_DRIVER_COMM_LOST, OAMR_SEVERITY_FAULT, OAMR_SOURCE_MOTOR_DRIVER, OAMR_LIFECYCLE_ACTIVE, true, OAMR_REASON_DRIVE_COMMS);
    }
    if (!obs->feedback_valid && obs->drive_configured && obs->zlac_hb_alive) {
        add_fault(out, OAMR_FAULT_DRIVER_FEEDBACK_INVALID, OAMR_SEVERITY_FAULT, OAMR_SOURCE_MOTOR_DRIVER, OAMR_LIFECYCLE_ACTIVE, true, 0u);
    }
    if (!obs->host_alive && obs->stop_cause == OAMR_STOP_HOST_HEARTBEAT) {
        add_fault(out, OAMR_FAULT_BASE_HOST_LINK_LOST, OAMR_SEVERITY_WARNING, OAMR_SOURCE_HOST_LINK, OAMR_LIFECYCLE_ACTIVE, true, OAMR_REASON_COMMS_LOST);
    }
    if (!obs->cmd_fresh && obs->stop_cause == OAMR_STOP_CMD_VEL_STALE) {
        /* non-latching (decision 3): clears on the next fresh command */
        add_fault(out, OAMR_FAULT_BASE_COMMAND_TIMEOUT, OAMR_SEVERITY_WARNING, OAMR_SOURCE_COMMAND, OAMR_LIFECYCLE_ACTIVE, true, 0u);
    }
    for (i = 0u; i < out->n_faults; ++i) {
        if (out->faults[i].severity == OAMR_SEVERITY_FAULT) {
            any_fault_severity = true;
        } else {
            any_warning = true;
        }
    }

    /* The first reason of the lock episode: the first fault seen after the episode began; the episode ends when motion is enabled (RUN). */
    if (obs->sup_state == OAMR_MOTION_ENABLED) {
        ctx->first_reason = 0u;
        ctx->episode_open = false;
    } else if (!ctx->episode_open && out->n_faults > 0u) {
        ctx->first_reason = out->faults[0].code;
        ctx->episode_open = true;
    }
    out->first_reason = ctx->first_reason;

    if (any_fault_severity) {
        out->state = (uint8_t)OAMR_STATE_FAULTED;
    } else if (any_warning) {
        out->state = (uint8_t)OAMR_STATE_DEGRADED;
    } else if (obs->drive_configured) {
        out->state = (uint8_t)OAMR_STATE_READY;
    } else {
        out->state = (uint8_t)OAMR_STATE_INITIALIZING;
    }

    /* E-01 operating state: LOCKED from boot; RUN only while motion is enabled. The readiness latch, UI Stop and the host stop of E-01 are not implemented: UNKNOWN. */
    out->operating_state = (uint8_t)(obs->sup_state == OAMR_MOTION_ENABLED ? OAMR_OPERATING_STATE_RUN : OAMR_OPERATING_STATE_LOCKED);
    out->command_acceptance = (uint8_t)(obs->sup_state == OAMR_MOTION_ENABLED ? OAMR_COMMAND_ACCEPTANCE_ACCEPTING : OAMR_COMMAND_ACCEPTANCE_REJECTING);
    if (obs->sup_state == OAMR_MOTION_ENABLED) {
        out->recovery = (uint8_t)OAMR_RECOVERY_NOT_REQUIRED;
    } else if (obs->stop_cause != OAMR_STOP_BOOT && obs->stop_cause != OAMR_STOP_NONE) {
        out->recovery = (uint8_t)OAMR_RECOVERY_REQUIRED;
    }
    out->host_link = (uint8_t)(obs->host_alive ? OAMR_HOST_LINK_OK : OAMR_HOST_LINK_LOST);

    switch (obs->sup_state) {
    case OAMR_MOTION_ENABLED:
        out->applied_command_state = (uint8_t)(obs->cmd_fresh ? OAMR_APPLIED_COMMAND_OK : OAMR_APPLIED_COMMAND_TIMEOUT);
        break;
    case OAMR_MOTION_STOPPING:
        out->applied_command_state = (uint8_t)OAMR_APPLIED_COMMAND_TIMEOUT;
        break;
    default:
        out->applied_command_state =
            (uint8_t)((obs->stop_cause == OAMR_STOP_BOOT || obs->stop_cause == OAMR_STOP_NONE) ? 0u : OAMR_APPLIED_COMMAND_INHIBITED);
        break;
    }
    if (obs->applied_valid && (obs->sup_state == OAMR_MOTION_ENABLED || obs->sup_state == OAMR_MOTION_STOPPING)) {
        out->applied_linear_x_mps = obs->applied_linear_mps;
        out->applied_angular_z_radps = obs->applied_angular_rps;
    }

    out->safety_ok = (uint8_t)(obs->y32 == (uint8_t)OAMR_Y32_STATE_CLOSED ? OAMR_OBS_YES : (obs->y32 == (uint8_t)OAMR_Y32_STATE_OPEN ? OAMR_OBS_NO : OAMR_OBS_UNKNOWN));
    out->safety_diagnosis = (uint16_t)(obs->y32 == (uint8_t)OAMR_Y32_STATE_OPEN ? OAMR_FAULT_PNOZ_DIAGNOSTIC_NOT_ENABLED
                                                                                : (obs->y32 == (uint8_t)OAMR_Y32_STATE_UNKNOWN ? OAMR_FAULT_SAFETY_INPUT_UNKNOWN : 0u));

    /* Subsystems the firmware can see: the motor driver and the encoders. */
    out->subsystems[0].subsystem = (uint8_t)OAMR_SUBSYSTEM_MOTOR_DRIVER;
    if (obs->drive_fault || obs->config_fault) {
        out->subsystems[0].state = (uint8_t)OAMR_SUBSYSTEM_STATE_DEGRADED;
        out->subsystems[0].fault_code = (uint16_t)(obs->drive_fault ? OAMR_FAULT_DRIVER_FAULT : OAMR_FAULT_DRIVE_CONFIG_MISMATCH);
    } else if (obs->drive_configured && obs->zlac_hb_alive && obs->bus_ok) {
        out->subsystems[0].state = (uint8_t)OAMR_SUBSYSTEM_STATE_OK;
    } else if (obs->drive_configured) {
        out->subsystems[0].state = (uint8_t)OAMR_SUBSYSTEM_STATE_STALE;
        out->subsystems[0].fault_code = (uint16_t)OAMR_FAULT_DRIVER_COMM_LOST;
    }
    out->subsystems[1].subsystem = (uint8_t)OAMR_SUBSYSTEM_ENCODERS;
    if (obs->feedback_valid) {
        out->subsystems[1].state = (uint8_t)OAMR_SUBSYSTEM_STATE_OK;
        out->subsystems[1].data_age_ms = obs->feedback_age_ms;
    } else if (obs->drive_configured) {
        out->subsystems[1].state = (uint8_t)OAMR_SUBSYSTEM_STATE_STALE;
        out->subsystems[1].fault_code = (uint16_t)OAMR_FAULT_DRIVER_FEEDBACK_INVALID;
    }
    out->n_subsystems = 2u;

    if (obs->speed_limit_mps > 0.0f) {
        out->constraints[0].type = (uint8_t)OAMR_CONSTRAINT_SPEED_LIMIT;
        out->constraints[0].value = obs->speed_limit_mps;
        out->n_constraints = 1u;
    }

    out->reset_cause = (uint8_t)obs->reset_cause;
    out->reset_flags_raw = obs->reset_flags_raw;
}

void oamr_base_aux_fill(const oamr_base_obs_t *obs, oamr_base_aux_t *out)
{
    if (obs == NULL || out == NULL) {
        return;
    }
    {
        const uint32_t seq = out->sequence;
        (void)memset(out, 0, sizeof(*out));
        out->sequence = seq;
    }
    out->contract_version = (uint16_t)OAMR_BASE_CONTRACT_VERSION;
    out->boot_id = obs->boot_id;
    out->monotonic_us = obs->now_us;
    /* The lift permit (lane H, Phase 3): the producer's report when it gives one (an age bound that is not 0). Without a producer it is the placeholder: UNKNOWN with
     * the reason UNKNOWN and a maximum age of 0 (the contract: a zero maximum age is invalid, so the report cannot be read as a permit). */
    if (obs->lift_permit_max_age_ms != 0u) {
        out->lift_permit = obs->lift_permit;
        out->lift_permit_reason_code = obs->lift_permit_reason_code;
        out->lift_permit_max_age_ms = obs->lift_permit_max_age_ms;
    } else {
        out->lift_permit = (uint8_t)OAMR_OBS_UNKNOWN;
        out->lift_permit_reason_code = 1u;
        out->lift_permit_max_age_ms = 0u;
    }
}

void oamr_base_pacer_init(oamr_base_pacer_t *p, uint64_t period_us)
{
    if (p != NULL) {
        (void)memset(p, 0, sizeof(*p));
        p->period_us = period_us;
    }
}

bool oamr_base_pacer_due(oamr_base_pacer_t *p, uint64_t now_us, uint32_t *sequence)
{
    if (p == NULL || p->period_us == 0u) {
        return false;
    }
    if (p->started && now_us < p->last_us) {
        p->started = false; /* the clock went back: start the period again */
    }
    if (p->started && (now_us - p->last_us) < p->period_us) {
        return false;
    }
    /* Keep the cadence (no drift) while the loop keeps up; after a long gap start from now. */
    if (p->started && (now_us - p->last_us) < 2u * p->period_us) {
        p->last_us += p->period_us;
    } else {
        p->last_us = now_us;
    }
    p->started = true;
    p->sequence++;
    if (sequence != NULL) {
        *sequence = p->sequence;
    }
    return true;
}

void oamr_base_stopped_init(oamr_base_stopped_t *s, float rpm_threshold, uint64_t hold_us)
{
    if (s != NULL) {
        (void)memset(s, 0, sizeof(*s));
        s->rpm_threshold = rpm_threshold;
        s->hold_us = hold_us;
    }
}

bool oamr_base_stopped_update(oamr_base_stopped_t *s, uint64_t now_us, bool valid, float left_rpm, float right_rpm)
{
    if (s == NULL) {
        return false;
    }
    if (!valid || !isfinite(left_rpm) || !isfinite(right_rpm)) {
        s->known = false;
        s->qualifying = false;
        s->below_since_us = 0u;
        s->stopped = false;
        return false;
    }
    s->known = true;
    if (fabsf(left_rpm) >= s->rpm_threshold || fabsf(right_rpm) >= s->rpm_threshold) {
        s->qualifying = false;
        s->below_since_us = 0u;
        s->stopped = false;
        return false;
    }
    if (s->qualifying && now_us < s->below_since_us) {
        s->known = false; /* the clock went back: nothing can be said until it runs forward from a new start */
        s->qualifying = false;
        s->below_since_us = 0u;
        s->stopped = false;
        return false;
    }
    if (!s->qualifying) {
        s->qualifying = true; /* the first sample starts the hold, also at time zero */
        s->below_since_us = now_us;
    }
    s->stopped = (now_us - s->below_since_us) >= s->hold_us;
    return s->stopped;
}

void oamr_base_stopped_reset(oamr_base_stopped_t *s)
{
    if (s != NULL) {
        s->known = false;
        s->qualifying = false;
        s->below_since_us = 0u;
        s->stopped = false;
    }
}

uint32_t oamr_base_stopped_obs(const oamr_base_stopped_t *s)
{
    if (s == NULL || !s->known) {
        return OAMR_OBS_UNKNOWN;
    }
    return s->stopped ? OAMR_OBS_YES : OAMR_OBS_NO;
}

#define OAMR_BOOT_ID_MAGIC 0xB007ED01u

static uint32_t mix(uint32_t h, uint32_t v)
{
    h ^= v;
    h *= 16777619u;
    h ^= h >> 15;
    return h;
}

uint32_t oamr_boot_id_next(oamr_boot_id_state_t *state, const uint32_t sram_pattern[8], const uint32_t uid[3], uint32_t reset_flags)
{
    if (state == NULL) {
        return 0u;
    }
    if (state->magic == OAMR_BOOT_ID_MAGIC && state->check == ~state->counter) {
        state->counter += 1u; /* a warm reset: always another value than the last boot */
    } else {
        uint32_t h = 2166136261u;
        uint32_t i;

        for (i = 0u; i < 8u; ++i) {
            h = mix(h, sram_pattern != NULL ? sram_pattern[i] : 0u);
        }
        for (i = 0u; i < 3u; ++i) {
            h = mix(h, uid != NULL ? uid[i] : 0u);
        }
        h = mix(h, reset_flags);
        state->counter = h;
    }
    if (state->counter == 0u) {
        state->counter = 1u; /* 0 is "unknown" for an identity */
    }
    state->magic = OAMR_BOOT_ID_MAGIC;
    state->check = ~state->counter;
    return state->counter;
}

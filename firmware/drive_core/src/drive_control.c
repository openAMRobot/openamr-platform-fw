/* SPDX-License-Identifier: MIT */
#include "oamr/drive_control.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static const oamr_twist_t zero_twist = {0.0f, 0.0f};

const char *oamr_drive_mismatch_name(oamr_drive_mismatch_t mismatch)
{
    switch (mismatch) {
    case OAMR_DRIVE_MISMATCH_NONE:
        return "none";
    case OAMR_DRIVE_MISMATCH_PROFILE:
        return "profile";
    case OAMR_DRIVE_MISMATCH_BACKEND_PROFILE:
        return "backend_profile";
    case OAMR_DRIVE_MISMATCH_GEOMETRY:
        return "geometry";
    case OAMR_DRIVE_MISMATCH_LIMITS:
        return "limits";
    case OAMR_DRIVE_MISMATCH_ODOMETRY:
        return "odometry";
    case OAMR_DRIVE_MISMATCH_BACKEND_CONFIG:
        return "backend_config";
    default:
        return "unknown";
    }
}

static void check_config(oamr_drive_control_t *control)
{
    const oamr_drive_control_config_t *cfg = &control->config;

    control->config_inhibit = 0u;
    control->mismatch = OAMR_DRIVE_MISMATCH_NONE;
    if (cfg->configured_profile != control->build_profile) {
        control->config_inhibit |= OAMR_DRIVE_INHIBIT_PROFILE;
        control->mismatch = OAMR_DRIVE_MISMATCH_PROFILE;
    } else if (control->backend.ops->profile != control->build_profile) {
        control->config_inhibit |= OAMR_DRIVE_INHIBIT_PROFILE;
        control->mismatch = OAMR_DRIVE_MISMATCH_BACKEND_PROFILE;
    } else if (!oamr_diff_geometry_valid(&cfg->geometry)) {
        control->config_inhibit |= OAMR_DRIVE_INHIBIT_CONFIG;
        control->mismatch = OAMR_DRIVE_MISMATCH_GEOMETRY;
    } else if (!oamr_motion_limits_valid(&cfg->limits)) {
        control->config_inhibit |= OAMR_DRIVE_INHIBIT_CONFIG;
        control->mismatch = OAMR_DRIVE_MISMATCH_LIMITS;
    } else if (!oamr_odometry_config_valid(&cfg->odometry) ||
               cfg->odometry.geometry.wheel_radius_m != cfg->geometry.wheel_radius_m ||
               cfg->odometry.geometry.track_m != cfg->geometry.track_m) {
        control->config_inhibit |= OAMR_DRIVE_INHIBIT_CONFIG;
        control->mismatch = OAMR_DRIVE_MISMATCH_ODOMETRY;
    }
}

oamr_status_t oamr_drive_control_init(oamr_drive_control_t *control,
                                      oamr_drive_profile_t build_profile,
                                      const oamr_drive_control_config_t *config,
                                      oamr_drive_backend_t backend,
                                      const void *backend_config,
                                      const oamr_drive_safety_hooks_t *hooks, uint64_t now_us)
{
    const oamr_drive_backend_ops_t *ops = backend.ops;

    if (control == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(control, 0, sizeof(*control));
    if (ops == NULL || ops->init == NULL || ops->configure == NULL || ops->poll == NULL ||
        ops->set_wheel_velocities == NULL || ops->read_state == NULL ||
        ops->read_odometry_counts == NULL || ops->pop_fault == NULL) {
        return OAMR_STATUS_INVALID;
    }
    control->build_profile = build_profile;
    control->backend = backend;
    control->hooks = hooks;
    if (config != NULL) {
        control->config = *config;
    }
    check_config(control);
    if (ops->init(backend.ctx, backend_config, now_us) != OAMR_STATUS_OK &&
        control->mismatch == OAMR_DRIVE_MISMATCH_NONE) {
        control->config_inhibit |= OAMR_DRIVE_INHIBIT_CONFIG;
        control->mismatch = OAMR_DRIVE_MISMATCH_BACKEND_CONFIG;
    }
    (void)ops->configure(backend.ctx, now_us);
    if (oamr_odometry_init(&control->odometry, &control->config.odometry) != OAMR_STATUS_OK) {
        control->config_inhibit |= OAMR_DRIVE_INHIBIT_CONFIG;
    }
    control->status.build_profile = build_profile;
    control->status.configured_profile = control->config.configured_profile;
    control->status.mismatch = control->mismatch;
    control->status.inhibit = control->config_inhibit | OAMR_DRIVE_INHIBIT_COMMAND;
    control->status.permit = OAMR_DRIVE_PERMIT_DENIED;
    control->have_tick = true; /* the first tick's dt counts from init */
    control->last_tick_us = now_us;
    control->initialised = true;
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_drive_control_set_command(oamr_drive_control_t *control,
                                             const oamr_twist_t *command, uint64_t stamp_us)
{
    if (control == NULL || !control->initialised) {
        return OAMR_STATUS_INVALID;
    }
    if (command == NULL || stamp_us == 0u || !isfinite(command->linear_mps) ||
        !isfinite(command->angular_rps)) {
        control->status.commands_rejected += 1u;
        return OAMR_STATUS_INVALID;
    }
    if (control->have_command && stamp_us < control->command_us) {
        control->status.commands_rejected += 1u;
        return OAMR_STATUS_STALE;
    }
    control->command = *command;
    control->command_us = stamp_us;
    control->have_command = true;
    control->status.command = *command;
    control->status.command_us = stamp_us;
    return OAMR_STATUS_OK;
}

static void handle_faults(oamr_drive_control_t *control)
{
    oamr_drive_fault_report_t report;
    const oamr_drive_backend_ops_t *ops = control->backend.ops;
    uint32_t guard;

    for (guard = 0u; guard < 32u; ++guard) {
        if (!ops->pop_fault(control->backend.ctx, &report)) {
            break;
        }
        control->status.faults_reported += 1u;
        if (report.kind == OAMR_DRIVE_FAULT_DRIVE_RESTART ||
            report.kind == OAMR_DRIVE_FAULT_BUS_RECOVERED ||
            report.kind == OAMR_DRIVE_FAULT_BUS_OFF) {
            oamr_odometry_reset_reference(&control->odometry);
            control->status.odometry_valid = false;
            if (control->build_profile == OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN &&
                control->command_us <= report.at_us) {
                oamr_drive_control_invalidate_command(control);
            }
        }
        if (control->hooks != NULL && control->hooks->report_fault != NULL) {
            control->hooks->report_fault(control->hooks->ctx, &report);
        }
    }
}

static void update_odometry(oamr_drive_control_t *control)
{
    oamr_drive_counts_t counts;
    const oamr_drive_backend_ops_t *ops = control->backend.ops;

    if (ops->read_odometry_counts(control->backend.ctx, &counts) != OAMR_STATUS_OK ||
        !counts.valid || counts.seq == 0u) {
        control->status.odometry_valid = false;
        oamr_odometry_reset_reference(&control->odometry);
        return;
    }
    if (counts.seq == control->last_counts_seq) {
        return;
    }
    control->last_counts_seq = counts.seq;
    if (oamr_odometry_update(&control->odometry, counts.left, counts.right, NULL) ==
        OAMR_STATUS_ERROR) {
        control->status.odometry_jumps += 1u;
    }
    control->status.pose = control->odometry.pose;
    control->status.odometry_sample_us = counts.sample_us;
    control->status.odometry_valid = control->odometry.have_reference;
}

static uint32_t control_inhibit(const oamr_drive_control_t *control,
                                const oamr_drive_backend_state_t *backend_state, uint64_t now_us)
{
    uint32_t inhibit = control->config_inhibit | backend_state->inhibit;
    if (control->hooks == NULL) {
        inhibit |= OAMR_DRIVE_INHIBIT_NO_PROVIDER;
    }
    if (!control->have_command || control->hooks == NULL ||
        control->hooks->command_fresh == NULL ||
        !control->hooks->command_fresh(control->hooks->ctx, control->command_us, now_us)) {
        inhibit |= OAMR_DRIVE_INHIBIT_COMMAND;
    }

    return inhibit;
}

static oamr_drive_permit_t control_permit(const oamr_drive_control_t *control,
                                         const oamr_drive_backend_state_t *backend_state,
                                         const oamr_wheel_speeds_t *wheels, uint32_t inhibit,
                                         uint64_t now_us)
{
    oamr_drive_safety_view_t view;
    oamr_drive_permit_t permit = OAMR_DRIVE_PERMIT_DENIED;

    if (control->hooks != NULL && control->hooks->permit != NULL) {
        (void)memset(&view, 0, sizeof(view));
        view.now_us = now_us;
        view.inhibit = inhibit;
        view.readback_all_match = backend_state->readback == OAMR_DRIVE_READBACK_MATCH;
        view.heartbeat_alive = backend_state->heartbeat_alive;
        view.heartbeat_age_us = backend_state->heartbeat_age_us;
        view.nmt_state = backend_state->nmt_state;
        view.statusword = backend_state->statusword;
        view.statusword_valid = backend_state->statusword_valid;
        view.cia402_state = backend_state->cia402_state;
        view.bus_off = backend_state->bus_off;
        view.left_feedback_valid = backend_state->left.valid;
        view.right_feedback_valid = backend_state->right.valid;
        view.left_target_rad_s = wheels->left_rad_s;
        view.right_target_rad_s = wheels->right_rad_s;
        permit = control->hooks->permit(control->hooks->ctx, &view);
        if (permit != OAMR_DRIVE_PERMIT_GRANTED) {
            permit = OAMR_DRIVE_PERMIT_DENIED;
        }
    }
    return permit;
}

bool oamr_drive_control_target_allowed(const oamr_drive_control_t *control, uint64_t now_us)
{
    oamr_drive_backend_state_t backend_state = {0};

    if (control == NULL || !control->initialised ||
        control->backend.ops->read_state(control->backend.ctx, now_us, &backend_state) !=
            OAMR_STATUS_OK) {
        return false;
    }
    uint32_t inhibit = control_inhibit(control, &backend_state, now_us);
    return inhibit == 0u &&
           control_permit(control, &backend_state, &control->status.sent, inhibit, now_us) ==
               OAMR_DRIVE_PERMIT_GRANTED;
}

void oamr_drive_control_invalidate_command(oamr_drive_control_t *control)
{
    control->have_command = false;
    control->previous = zero_twist;
}

void oamr_drive_control_clear_command(oamr_drive_control_t *control)
{
    if (control != NULL) {
        oamr_drive_control_invalidate_command(control);
        control->command_us = 0u;
        control->status.command_us = 0u;
        control->command = zero_twist;
        control->shadow = zero_twist;
    }
}

oamr_status_t oamr_drive_control_tick(oamr_drive_control_t *control, uint64_t now_us)
{
    const oamr_drive_backend_ops_t *ops;
    oamr_drive_status_t *st;
    oamr_drive_backend_state_t backend_state;
    oamr_twist_t target = zero_twist;
    oamr_twist_t limited = zero_twist;
    oamr_twist_t shadow_limited = zero_twist;
    oamr_wheel_speeds_t wheels = {0.0f, 0.0f};
    oamr_wheel_speeds_t zero_wheels = {0.0f, 0.0f};
    uint32_t inhibit;
    float dt_s = 0.0f;
    bool clamped = false;
    bool scaled = false;
    bool pass = false;
    oamr_drive_permit_t permit = OAMR_DRIVE_PERMIT_DENIED;

    if (control == NULL || !control->initialised) {
        return OAMR_STATUS_INVALID;
    }
    ops = control->backend.ops;
    st = &control->status;
    if (control->have_tick) {
        if (now_us < control->last_tick_us) {
            /* Clock went back: no motion step, limiters restart from zero. */
            control->previous = zero_twist;
            control->shadow = zero_twist;
        } else {
            dt_s = (float)(now_us - control->last_tick_us) * 1.0e-6f;
        }
    }
    control->have_tick = true;
    control->last_tick_us = now_us;

    (void)ops->poll(control->backend.ctx, now_us);
    handle_faults(control);
    (void)memset(&backend_state, 0, sizeof(backend_state));
    (void)ops->read_state(control->backend.ctx, now_us, &backend_state);
    update_odometry(control);

    if ((backend_state.inhibit & OAMR_DRIVE_INHIBIT_BUS) != 0u) {
        oamr_drive_control_invalidate_command(control);
    }
    inhibit = control_inhibit(control, &backend_state, now_us);

    /* Two ramps from the same shaping. The status ramp ("shadow") follows the
     * command as if the drive were enabled, so the status shows what the
     * limits make of the command on PR 1. The sent ramp starts from what was
     * actually sent last tick: zero while disabled, so enabling never steps. */
    if (oamr_diff_geometry_valid(&control->config.geometry) &&
        oamr_motion_limits_valid(&control->config.limits)) {
        oamr_wheel_speeds_t shadow_wheels = {0.0f, 0.0f};
        /* With no freshness judge (no hooks, PR 1) the status ramp follows the
         * last command; it is status only and never sent. */
        bool no_judge = control->hooks == NULL || control->hooks->command_fresh == NULL;
        bool command_usable = control->have_command &&
                              (no_judge || (inhibit & OAMR_DRIVE_INHIBIT_COMMAND) == 0u);

        if (command_usable) {
            (void)oamr_motion_clamp_twist(&control->config.limits, &control->command, &target,
                                          &clamped);
        } else {
            control->shadow = zero_twist;
        }
        (void)oamr_motion_rate_limit(&control->config.limits, &control->shadow, &target, dt_s,
                                     &shadow_limited);
        control->shadow = shadow_limited;
        (void)oamr_diff_inverse(&control->config.geometry, &shadow_limited, &shadow_wheels);
        (void)oamr_motion_limit_wheels(&control->config.limits, &control->config.geometry,
                                       &shadow_wheels, &scaled);
        st->computed = shadow_wheels;

        (void)oamr_motion_rate_limit(&control->config.limits, &control->previous, &target, dt_s,
                                     &limited);
        (void)oamr_diff_inverse(&control->config.geometry, &limited, &wheels);
        (void)oamr_motion_limit_wheels(&control->config.limits, &control->config.geometry,
                                       &wheels, NULL);
    } else {
        st->computed.left_rad_s = 0.0f;
        st->computed.right_rad_s = 0.0f;
    }
    if (clamped) {
        st->clamped += 1u;
    }
    if (scaled) {
        st->wheel_scaled += 1u;
    }

    permit = control_permit(control, &backend_state, &wheels, inhibit, now_us);
    if (permit == OAMR_DRIVE_PERMIT_GRANTED && inhibit != 0u) {
        st->permit_overridden += 1u;
    }
    pass = (permit == OAMR_DRIVE_PERMIT_GRANTED) && (inhibit == 0u);

    if (pass) {
        (void)ops->set_wheel_velocities(control->backend.ctx, &wheels, now_us);
        control->previous = limited;
        st->sent = wheels;
        st->state = OAMR_DRIVE_STATE_TARGETS_PASSED;
    } else {
        (void)ops->set_wheel_velocities(control->backend.ctx, &zero_wheels, now_us);
        control->previous = zero_twist;
        st->sent = zero_wheels;
        st->state = OAMR_DRIVE_STATE_DISABLED;
        st->disabled_ticks += 1u;
    }

    if (control->hooks != NULL && control->hooks->request_state != NULL) {
        bool want = (inhibit == 0u);
        if (want != control->requested_enabled) {
            control->requested_enabled = want;
            control->hooks->request_state(control->hooks->ctx,
                                          want ? OAMR_DRIVE_REQ_OPERATION_ENABLED
                                               : OAMR_DRIVE_REQ_DISABLED);
        }
    }

    st->inhibit = inhibit;
    st->permit = permit;
    st->backend = backend_state;
    st->limited = shadow_limited;
    st->measured_valid = backend_state.left.valid && backend_state.right.valid;
    if (st->measured_valid) {
        oamr_wheel_speeds_t measured = {backend_state.left.rad_s, backend_state.right.rad_s};
        (void)oamr_diff_forward(&control->config.geometry, &measured, &st->measured);
    } else {
        st->measured = zero_twist;
    }
    st->mismatch = control->mismatch;
    st->ticks += 1u;
    return OAMR_STATUS_OK;
}

const oamr_drive_status_t *oamr_drive_control_status(const oamr_drive_control_t *control)
{
    return control == NULL ? NULL : &control->status;
}

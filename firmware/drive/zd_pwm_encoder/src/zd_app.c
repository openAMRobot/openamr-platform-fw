/* SPDX-License-Identifier: MIT */
#include "oamr/zd_app.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

oamr_status_t oamr_zd_app_init_config(oamr_zd_app_t *app, oamr_zd_read_counter_fn read_counter,
                                      void *counter_ctx, const oamr_zd_output_ops_t *real_output,
                                      uint32_t pwm_period, const oamr_drive_safety_hooks_t *hooks,
                                      uint64_t now_us, oamr_zd_board_config_fn board_config)
{
    oamr_drive_backend_t be;
    oamr_status_t s;

    if (app == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(app, 0, sizeof(*app));
    app->last_host_activity_us = now_us;
    oamr_zd_output_log_init(&app->log);
    oamr_zd_lab_backend_config(&app->backend_cfg);
    app->backend_cfg.read_counter = read_counter;
    app->backend_cfg.counter_ctx = counter_ctx;
    app->backend_cfg.pwm_period = pwm_period;
    if (real_output != NULL) {
        app->backend_cfg.output = *real_output;
        app->real_output = true;
    } else {
        app->backend_cfg.output = oamr_zd_output_log_ops(&app->log);
    }
    oamr_zd_lab_drive_config(&app->drive_cfg);
    if (board_config != NULL) {
        board_config(&app->backend_cfg, &app->drive_cfg);
    }
    be.ops = &oamr_zd_pwm_encoder_ops;
    be.ctx = &app->backend;
    app->have_hooks = (hooks != NULL);
    s = oamr_drive_control_init(&app->ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &app->drive_cfg, be,
                                &app->backend_cfg, hooks, now_us);
    app->initialised = (s == OAMR_STATUS_OK);
    if (s == OAMR_STATUS_OK) {
        if (!app->backend.configured) {
            s = OAMR_STATUS_INVALID;
        } else if (app->backend.out.state != OAMR_ZD_OUT_READY) {
            /* Startup disable not confirmed. The drive core also holds
             * CONFIG inhibit (the backend init reported the failure). */
            s = OAMR_STATUS_ERROR;
        } else if (oamr_drive_control_status(&app->ctl)->mismatch !=
                   OAMR_DRIVE_MISMATCH_NONE) {
            s = OAMR_STATUS_INVALID;
        }
    }
    app->init_status = s;
    return s;
}

oamr_status_t oamr_zd_app_init(oamr_zd_app_t *app, oamr_zd_read_counter_fn read_counter,
                               void *counter_ctx, const oamr_zd_output_ops_t *real_output,
                               uint32_t pwm_period, const oamr_drive_safety_hooks_t *hooks,
                               uint64_t now_us)
{
    return oamr_zd_app_init_config(app, read_counter, counter_ctx, real_output, pwm_period, hooks,
                                   now_us, NULL);
}

static void note(oamr_zd_app_t *app, oamr_zd_event_t e, uint32_t detail, uint64_t now_us)
{
    /* Always in the log, and in the real adapter's own note hook if any. */
    oamr_zd_output_ops_t log_ops = oamr_zd_output_log_ops(&app->log);
    log_ops.note(log_ops.ctx, e, detail, now_us);
    if (app->real_output) {
        oamr_zd_output_note(&app->backend.out, e, detail, now_us);
    }
}

oamr_zd_cmd_result_t oamr_zd_app_cmd_vel(oamr_zd_app_t *app, double lin_x, double lin_y,
                                         double lin_z, double ang_x, double ang_y, double ang_z,
                                         uint64_t now_us)
{
    oamr_zd_cmd_result_t r = OAMR_ZD_CMD_ACCEPTED;
    oamr_twist_t t;

    if (app == NULL || !app->initialised) {
        return OAMR_ZD_CMD_REJECTED_CORE;
    }
    if (!isfinite(lin_x) || !isfinite(lin_y) || !isfinite(lin_z) || !isfinite(ang_x) ||
        !isfinite(ang_y) || !isfinite(ang_z)) {
        r = OAMR_ZD_CMD_REJECTED_NONFINITE;
    } else if (fabs(lin_x) > OAMR_ZD_CMD_MAX_ABS_LINEAR_MPS ||
               fabs(ang_z) > OAMR_ZD_CMD_MAX_ABS_ANGULAR_RPS) {
        r = OAMR_ZD_CMD_REJECTED_RANGE;
    } else if (lin_y != 0.0 || lin_z != 0.0 || ang_x != 0.0 || ang_y != 0.0) {
        /* Differential base: a holonomic component cannot be followed. */
        r = OAMR_ZD_CMD_REJECTED_HOLONOMIC;
    } else {
        t.linear_mps = (float)lin_x;
        t.angular_rps = (float)ang_z;
        if (oamr_drive_control_set_command(&app->ctl, &t, now_us) != OAMR_STATUS_OK) {
            r = OAMR_ZD_CMD_REJECTED_CORE;
        }
    }
    if (r == OAMR_ZD_CMD_ACCEPTED) {
        app->n.cmd_accepted += 1u;
        app->last_cmd_us = now_us;
        app->cmd_stale_reported = false;
    } else {
        app->n.cmd_rejected += 1u;
        note(app, OAMR_ZD_EVT_CMD_REJECTED, (uint32_t)r, now_us);
    }
    return r;
}

static bool tune_field_ok(double v)
{
    return isfinite(v) && v >= 0.0 && v <= 1.0e6;
}

oamr_status_t oamr_zd_app_tune(oamr_zd_app_t *app, double lin_x, double lin_y, double lin_z,
                               double ang_x, double ang_y, double ang_z)
{
    oamr_zd_tuning_t t[OAMR_ZD_WHEELS];
    uint8_t w;

    if (app == NULL || !app->initialised) {
        return OAMR_STATUS_INVALID;
    }
    if (!tune_field_ok(lin_x) || !tune_field_ok(lin_y) || !tune_field_ok(lin_z) ||
        !isfinite(ang_x) || !isfinite(ang_y) || !isfinite(ang_z)) {
        app->n.tune_rejected += 1u;
        return OAMR_STATUS_INVALID;
    }
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        t[w] = app->backend.wheel[w].cfg.tuning;
        t[w].kp = (float)lin_x;
        t[w].ki = (float)lin_y;
        t[w].kd = (float)lin_z;
        if (ang_y > 0.0) {
            t[w].kff = (float)ang_y;
        }
        if (ang_z >= 0.0) {
            t[w].dither_amp = (float)ang_z;
        }
    }
    if (ang_x > 0.0) {
        t[OAMR_ZD_WHEEL_RIGHT].output_gain = (float)ang_x;
    }
    if (!oamr_zd_tuning_valid(&t[0]) || !oamr_zd_tuning_valid(&t[1])) {
        app->n.tune_rejected += 1u;
        return OAMR_STATUS_INVALID;
    }
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        (void)oamr_zd_wheel_set_tuning(&app->backend.wheel[w], &t[w]);
    }
    app->n.tune_accepted += 1u;
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_zd_app_enc_cal(oamr_zd_app_t *app, const float *data, uint32_t n)
{
    uint32_t i;
    if (app == NULL || !app->initialised) {
        return OAMR_STATUS_INVALID;
    }
    if (data == NULL || n < 2u * OAMR_ZD_CAL_BINS) {
        app->n.cal_rejected += 1u;
        return OAMR_STATUS_INVALID;
    }
    /* Check both halves before loading either: all or nothing. */
    for (i = 0u; i < 2u * OAMR_ZD_CAL_BINS; ++i) {
        if (!isfinite(data[i]) || data[i] < OAMR_ZD_CAL_MIN || data[i] > OAMR_ZD_CAL_MAX) {
            app->n.cal_rejected += 1u;
            return OAMR_STATUS_INVALID;
        }
    }
    (void)oamr_zd_wheel_load_cal(&app->backend.wheel[OAMR_ZD_WHEEL_LEFT], data, OAMR_ZD_CAL_BINS);
    (void)oamr_zd_wheel_load_cal(&app->backend.wheel[OAMR_ZD_WHEEL_RIGHT],
                                 data + OAMR_ZD_CAL_BINS, OAMR_ZD_CAL_BINS);
    app->n.cal_accepted += 1u;
    return OAMR_STATUS_OK;
}

void oamr_zd_app_host_link(oamr_zd_app_t *app, bool up, uint64_t now_us)
{
    if (app == NULL || !app->initialised || app->host_up == up) {
        return;
    }
    app->host_up = up;
    if (up && !app->host_loss_latched) {
        app->last_host_activity_us = now_us;
    }
    if (up) {
        app->n.host_ups += 1u;
        if (app->host_loss_latched) {
            oamr_drive_control_clear_command(&app->ctl);
            oamr_zd_backend_enable_outputs(&app->backend, false, now_us);
        }
        note(app, OAMR_ZD_EVT_HOST_UP, app->n.host_ups, now_us);
    } else {
        app->n.host_downs += 1u;
        oamr_drive_control_clear_command(&app->ctl);
        oamr_zd_backend_enable_outputs(&app->backend, false, now_us);
        (void)oamr_zd_output_set(&app->backend.out, 0u, 0.0f, now_us);
        (void)oamr_zd_output_set(&app->backend.out, 1u, 0.0f, now_us);
        note(app, OAMR_ZD_EVT_HOST_DOWN, app->n.host_downs, now_us);
    }
}

void oamr_zd_app_host_activity(oamr_zd_app_t *app, uint64_t now_us)
{
    if (app != NULL && app->initialised && !app->host_loss_latched) {
        app->last_host_activity_us = now_us;
    }
}

bool oamr_zd_app_reenable(oamr_zd_app_t *app, uint64_t now_us)
{
    if (app == NULL || !app->initialised) {
        return false;
    }
    app->host_loss_latched = false;
    app->last_host_activity_us = now_us;
    oamr_drive_control_clear_command(&app->ctl);
    oamr_zd_backend_enable_outputs(&app->backend, false, now_us);
    return true;
}

void oamr_zd_app_revalidate_session(oamr_zd_app_t *app, uint64_t now_us)
{
    if (app != NULL && app->initialised) {
        app->last_host_activity_us = now_us;
    }
}

bool oamr_zd_app_host_permitted(const oamr_zd_app_t *app, uint64_t now_us)
{
    if (app == NULL || !app->initialised || app->host_loss_latched ||
        now_us < app->last_host_activity_us) {
        return false;
    }
    return (now_us - app->last_host_activity_us) < OAMR_ZD_HOST_SESSION_LOSS_US;
}

oamr_status_t oamr_zd_app_tick(oamr_zd_app_t *app, uint64_t now_us)
{
    if (app == NULL || !app->initialised) {
        return OAMR_STATUS_INVALID;
    }
    if (!oamr_zd_app_host_permitted(app, now_us)) {
        app->host_loss_latched = true;
        oamr_drive_control_clear_command(&app->ctl);
        oamr_zd_backend_enable_outputs(&app->backend, false, now_us);
    }
    /* Report a stale command once per command, at the H723 watchdog. This
     * is a log entry only; the reaction is the provider's (command_fresh). */
    if (app->last_cmd_us != 0u && !app->cmd_stale_reported &&
        !oamr_zd_command_fresh(app->backend_cfg.command_timeout_us, app->last_cmd_us, now_us)) {
        app->cmd_stale_reported = true;
        app->n.cmd_stale_events += 1u;
        note(app, OAMR_ZD_EVT_CMD_STALE,
             (now_us >= app->last_cmd_us) ? (uint32_t)((now_us - app->last_cmd_us) / 1000u)
                                          : 0xFFFFFFFFu,
             now_us);
    }
    app->n.ticks += 1u;
    return oamr_drive_control_tick(&app->ctl, now_us);
}

void oamr_zd_app_set_encoder_source(oamr_zd_app_t *app, oamr_zd_enc_source_t source,
                                    bool ready)
{
    if (app != NULL) {
        app->encoder_source = source;
        app->encoder_source_ready = ready && source != OAMR_ZD_ENC_SOURCE_NONE;
    }
}

void oamr_zd_app_readiness(const oamr_zd_app_t *app, uint64_t now_us, oamr_zd_readiness_t *r)
{
    uint8_t w;
    uint64_t fresh_us;
    if (r == NULL) {
        return;
    }
    (void)memset(r, 0, sizeof(*r));
    r->output_state = OAMR_ZD_OUT_NOT_READY;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        r->observation_age_us[w] = UINT64_MAX;
    }
    if (app == NULL || !app->initialised) {
        return;
    }
    r->app_init_ok = (app->init_status == OAMR_STATUS_OK);
    r->encoder_source = app->encoder_source;
    r->encoder_source_ready = app->encoder_source_ready;
    fresh_us = (uint64_t)OAMR_ZD_OBSERVATION_FRESH_PERIODS * app->backend_cfg.control_period_us;
    r->encoders_ready = r->encoder_source_ready && app->backend.configured;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        const oamr_zd_quad_t *q = &app->backend.quad[w];
        if (q->samples != 0u && now_us >= q->last_sample_us) {
            r->observation_age_us[w] = now_us - q->last_sample_us;
        }
        r->observation_fresh[w] = app->backend.st.valid[w] &&
                                  r->observation_age_us[w] <= fresh_us;
        r->encoder_suspect[w] = app->backend.st.suspect[w];
        if (!r->observation_fresh[w] || r->encoder_suspect[w] != 0u) {
            r->encoders_ready = false;
        }
    }
    r->output_state = app->backend.out.state;
    r->output_real = app->real_output;
    r->outputs_enabled = app->backend.out.enabled;
    r->permit_present = app->have_hooks;
    r->permit_granted =
        oamr_drive_control_status(&app->ctl)->permit == OAMR_DRIVE_PERMIT_GRANTED;
}

void oamr_zd_app_debug(const oamr_zd_app_t *app, oamr_zd_debug_t *d)
{
    uint8_t w;
    if (d == NULL) {
        return;
    }
    (void)memset(d, 0, sizeof(*d));
    if (app == NULL) {
        return;
    }
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        d->wheel[w].target_rpm = app->backend.st.target_rpm[w];
        d->wheel[w].measured_rpm = app->backend.st.measured_rpm[w];
        d->wheel[w].counts = app->backend.st.position[w];
        d->pwm[w] = app->backend.st.pwm[w];
    }
    oamr_zd_app_readiness(app, app->backend.sample_us, &d->ready);
}

void oamr_zd_app_odom(const oamr_zd_app_t *app, oamr_zd_odom_t *o)
{
    const oamr_drive_status_t *st;
    if (o == NULL) {
        return;
    }
    (void)memset(o, 0, sizeof(*o));
    if (app == NULL || !app->initialised) {
        return;
    }
    st = oamr_drive_control_status(&app->ctl);
    o->valid = st->odometry_valid;
    o->x_m = st->pose.x_m;
    o->y_m = st->pose.y_m;
    o->yaw_rad = st->pose.yaw_rad;
    if (st->measured_valid) {
        o->linear_mps = st->measured.linear_mps;
        o->angular_rps = st->measured.angular_rps;
    }
    /* The capture time of the count pair behind this pose, not the last poll:
     * a pose that no new sample has updated keeps its old stamp. */
    o->stamp_us = st->odometry_sample_us;
}

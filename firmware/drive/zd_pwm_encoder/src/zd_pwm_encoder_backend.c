/* SPDX-License-Identifier: MIT */
#include "oamr/zd_pwm_encoder_backend.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define RAD_S_PER_RPM 0.10471975511965977f /* 2 pi / 60 */

static oamr_zd_pwm_encoder_backend_t *self(void *ctx)
{
    oamr_zd_pwm_encoder_backend_t *b = (oamr_zd_pwm_encoder_backend_t *)ctx;
    if (b != NULL) {
        b->calls += 1u;
    }
    return b;
}

bool oamr_zd_backend_config_valid(const oamr_zd_backend_config_t *c)
{
    uint8_t w;
    if (c == NULL || c->read_counter == NULL || c->output.apply == NULL ||
        c->output.disable_all == NULL || c->pwm_period == 0u || c->control_period_us == 0u ||
        c->command_timeout_us == 0u || !isfinite(c->gear_ratio) || c->gear_ratio <= 0.0f ||
        c->encoder_suspect_window_us < 2u * c->control_period_us) {
        return false;
    }
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        if (!oamr_zd_quad_config_valid(&c->quad[w]) ||
            !oamr_zd_wheel_config_valid(&c->wheel[w])) {
            return false;
        }
    }
    /* One PWM scale for both wheels: the adapter maps pwm_max to full duty. */
    return c->wheel[0].tuning.pwm_max == c->wheel[1].tuning.pwm_max;
}

static oamr_status_t zd_init(void *ctx, const void *config, uint64_t now_us)
{
    oamr_zd_pwm_encoder_backend_t *b = self(ctx);
    const oamr_zd_backend_config_t *c = (const oamr_zd_backend_config_t *)config;
    oamr_status_t out_s;
    uint32_t calls;
    uint8_t w;

    if (b == NULL) {
        return OAMR_STATUS_INVALID;
    }
    calls = b->calls;
    (void)memset(b, 0, sizeof(*b));
    b->calls = calls;
    if (!oamr_zd_backend_config_valid(c)) {
        return OAMR_STATUS_INVALID;
    }
    b->cfg = *c;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        (void)oamr_zd_quad_init(&b->quad[w], &c->quad[w]);
        (void)oamr_zd_wheel_init(&b->wheel[w], &c->wheel[w]);
    }
    out_s = oamr_zd_output_init(&b->out, &c->output, c->pwm_period, c->wheel[0].tuning.pwm_max,
                                c->motor_invert[0], c->motor_invert[1], now_us);
    if (out_s == OAMR_STATUS_INVALID) {
        return OAMR_STATUS_INVALID;
    }
    b->st.command_timeout_us = c->command_timeout_us;
    /* Encoders stay observable when the output is not ready (bench
     * hand-turn test); the output itself refuses every request. */
    b->configured = true;
    b->st.output_state = b->out.state;
    /* Startup disable not confirmed: the failure is propagated. The drive
     * core then latches CONFIG inhibit for the life of this image. */
    return (out_s == OAMR_STATUS_OK) ? OAMR_STATUS_OK : OAMR_STATUS_ERROR;
}

static oamr_status_t zd_configure(void *ctx, uint64_t now_us)
{
    oamr_zd_pwm_encoder_backend_t *b = self(ctx);
    uint8_t w;
    (void)now_us;
    if (b == NULL || !b->configured) {
        return OAMR_STATUS_INVALID;
    }
    /* Nothing to read back from a ZBLD. Restart the encoder references so
     * a stale counter never produces a step. */
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        oamr_zd_quad_reseed(&b->quad[w]);
    }
    return OAMR_STATUS_OK;
}

static void mark_suspect(oamr_zd_pwm_encoder_backend_t *b, uint8_t w, uint32_t cause,
                         uint64_t now_us)
{
    if (b->st.suspect[w] == 0u) {
        b->st.suspect_events += 1u;
        b->fault_pending[w] = true;
        b->fault_at_us[w] = now_us;
    }
    b->st.suspect[w] |= cause;
}

/* Output driven with no edge for the window. Called after the outputs of
 * the tick are known (end of zd_set) and in poll. */
static void check_no_edge(oamr_zd_pwm_encoder_backend_t *b, uint8_t w, uint64_t now_us)
{
    uint64_t since;
    if (!b->driven[w]) {
        return;
    }
    since = b->driven_since_us[w];
    if (b->quad[w].last_edge_us != UINT64_MAX && b->quad[w].last_edge_us > since) {
        since = b->quad[w].last_edge_us;
    }
    if (now_us >= since && (now_us - since) >= b->cfg.encoder_suspect_window_us) {
        mark_suspect(b, w, OAMR_ZD_SUSPECT_NO_EDGE, now_us);
    }
}

static oamr_status_t zd_poll(void *ctx, uint64_t now_us)
{
    oamr_zd_pwm_encoder_backend_t *b = self(ctx);
    uint8_t w;
    if (b == NULL || !b->configured) {
        return OAMR_STATUS_INVALID;
    }
    b->sample_us = now_us;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        bool was_valid = b->was_valid[w];
        uint32_t raw = 0u;
        bool ok = b->cfg.read_counter(b->cfg.counter_ctx, w, &raw);
        oamr_zd_quad_result_t r = OAMR_ZD_QUAD_INVALID;
        if (ok) {
            r = oamr_zd_quad_update(&b->quad[w], raw, now_us);
            if (r == OAMR_ZD_QUAD_JUMP) {
                mark_suspect(b, w, OAMR_ZD_SUSPECT_JUMP, now_us);
            }
            if (b->quad[w].width_violations != b->seen_width_violations[w]) {
                b->seen_width_violations[w] = b->quad[w].width_violations;
                mark_suspect(b, w, OAMR_ZD_SUSPECT_WRAP_ANOMALY, now_us);
            }
        } else {
            b->st.counter_read_failures += 1u;
            oamr_zd_quad_reseed(&b->quad[w]);
        }
        /* A successful counter sample is fresh even when the wheel is
         * stationary. First-ever seed and rejected jumps do not qualify;
         * a reseeded stream needs its next accepted sample. */
        b->st.valid[w] = (r == OAMR_ZD_QUAD_DELTA) ||
                         (was_valid && r == OAMR_ZD_QUAD_SEEDED);
        if (b->st.valid[w]) {
            b->st.measured_rpm[w] = oamr_zd_wheel_measure(
                &b->wheel[w], b->quad[w].position,
                oamr_zd_quad_no_edge_us(&b->quad[w], now_us), now_us);
            if (!isfinite(b->st.measured_rpm[w])) {
                b->st.valid[w] = false;
            }
        }
        check_no_edge(b, w, now_us);
        if (b->st.suspect[w] != 0u) {
            b->st.valid[w] = false; /* reported as feedback not valid */
        }
        if (!b->st.valid[w]) {
            b->st.measured_rpm[w] = 0.0f;
        }
        /* A fresh zero-delta observation is valid even after the no-edge
         * speed estimator reports zero. A driven wheel never reaches this
         * path: its no-edge rule above latches SUSPECT instead. */
        b->st.position[w] = b->quad[w].position;
        if (b->was_valid[w] && !b->st.valid[w] && b->st.suspect[w] == 0u) {
            b->fault_pending[w] = true;
            b->fault_at_us[w] = now_us;
        }
        b->was_valid[w] = b->st.valid[w];
    }
    if (b->st.valid[0] && b->st.valid[1]) {
        b->counts_seq += 1u;
        if (b->counts_seq == 0u) {
            b->counts_seq = 1u;
        }
    }
    return OAMR_STATUS_OK;
}

static oamr_status_t zd_set(void *ctx, const oamr_wheel_speeds_t *wheels, uint64_t now_us)
{
    oamr_zd_pwm_encoder_backend_t *b = self(ctx);
    float target[OAMR_ZD_WHEELS] = {0.0f, 0.0f};
    oamr_status_t result = OAMR_STATUS_OK;
    uint8_t w;

    if (b == NULL || !b->configured) {
        return OAMR_STATUS_INVALID;
    }
    if (wheels != NULL && b->st.valid[0] && b->st.valid[1]) {
        target[0] = wheels->left_rad_s / RAD_S_PER_RPM;
        target[1] = wheels->right_rad_s / RAD_S_PER_RPM;
    }
    if (b->have_step && now_us > b->last_step_us &&
        (now_us - b->last_step_us) > (b->cfg.control_period_us * 3u) / 2u) {
        b->st.late_steps += 1u;
    }
    b->have_step = true;
    b->last_step_us = now_us;
    b->st.steps += 1u;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        float pwm = oamr_zd_wheel_step(&b->wheel[w], target[w], b->st.measured_rpm[w]);
        if (b->st.suspect[w] != 0u) {
            /* ENCODER_SUSPECT: the wheel loop output is held at zero until
             * rearm; the integrator does not wind up meanwhile. */
            oamr_zd_wheel_reset(&b->wheel[w]);
            pwm = 0.0f;
        }
        b->st.target_rpm[w] = b->wheel[w].dbg.target_rpm;
        b->st.pwm[w] = pwm;
        if (oamr_zd_output_set(&b->out, w, pwm, now_us) != OAMR_STATUS_OK) {
            result = OAMR_STATUS_ERROR;
        }
    }
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        bool driven = b->out.state == OAMR_ZD_OUT_READY && b->out.confirmed_valid[w] &&
                      b->out.confirmed[w].compare != 0u;
        if (driven && !b->driven[w]) {
            b->driven_since_us[w] = now_us;
        }
        b->driven[w] = driven;
    }
    b->st.outputs_enabled = b->out.enabled;
    b->st.output_state = b->out.state;
    return result;
}

static void fill_wheel(const oamr_zd_pwm_encoder_backend_t *b, uint8_t w, uint64_t now_us,
                       oamr_drive_wheel_feedback_t *fb)
{
    fb->valid = b->st.valid[w];
    fb->rad_s = b->st.valid[w] ? b->st.measured_rpm[w] * RAD_S_PER_RPM : 0.0f;
    fb->age_us = (b->quad[w].samples == 0u || now_us < b->quad[w].last_sample_us)
                     ? UINT64_MAX
                     : now_us - b->quad[w].last_sample_us;
}

static oamr_status_t zd_read_state(void *ctx, uint64_t now_us, oamr_drive_backend_state_t *state)
{
    oamr_zd_pwm_encoder_backend_t *b = self(ctx);
    if (state == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(state, 0, sizeof(*state));
    state->profile = OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER;
    state->nmt_state = 0xFFu;
    state->heartbeat_age_us = UINT64_MAX;
    state->left.age_us = UINT64_MAX;
    state->right.age_us = UINT64_MAX;
    if (b == NULL || !b->configured) {
        state->inhibit = OAMR_DRIVE_INHIBIT_CONFIG;
        state->readback = OAMR_DRIVE_READBACK_NOT_STARTED;
        return OAMR_STATUS_OK;
    }
    state->readback = OAMR_DRIVE_READBACK_MATCH; /* nothing to compare */
    fill_wheel(b, 0u, now_us, &state->left);
    fill_wheel(b, 1u, now_us, &state->right);
    if (!state->left.valid || !state->right.valid) {
        state->inhibit |= OAMR_DRIVE_INHIBIT_FEEDBACK;
    }
    if (b->out.state != OAMR_ZD_OUT_READY) {
        /* Output adapter not confirmed (startup disable failed, or an apply
         * or disable failed later): reported as an output failure, the
         * Option B counterpart of a transmit failure. */
        state->inhibit |= OAMR_DRIVE_INHIBIT_BUS;
    }
    state->frames_sent = b->out.requests;
    state->tx_failures = b->out.adapter_failures;
    state->rx_rejected = b->quad[0].jumps + b->quad[1].jumps;
    return OAMR_STATUS_OK;
}

static oamr_status_t zd_counts(void *ctx, oamr_drive_counts_t *counts)
{
    oamr_zd_pwm_encoder_backend_t *b = self(ctx);
    if (counts == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(counts, 0, sizeof(*counts));
    if (b == NULL || !b->configured || b->counts_seq == 0u ||
        !b->st.valid[0] || !b->st.valid[1]) {
        return OAMR_STATUS_OK;
    }
    counts->valid = true;
    counts->seq = b->counts_seq;
    counts->left = b->quad[0].position;
    counts->right = b->quad[1].position;
    counts->sample_us = b->sample_us;
    return OAMR_STATUS_OK;
}

static bool zd_pop_fault(void *ctx, oamr_drive_fault_report_t *report)
{
    oamr_zd_pwm_encoder_backend_t *b = self(ctx);
    uint8_t w;
    if (b == NULL || report == NULL) {
        return false;
    }
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        if (b->fault_pending[w]) {
            b->fault_pending[w] = false;
            (void)memset(report, 0, sizeof(*report));
            report->kind = OAMR_DRIVE_FAULT_FEEDBACK_LOST;
            report->at_us = b->fault_at_us[w];
            /* wheel in bits 0..7, OAMR_ZD_SUSPECT_* cause in bits 8..15
             * (0: counter read failure or invalid sample) */
            report->detail = (uint32_t)w | ((b->st.suspect[w] & 0xFFu) << 8);
            return true;
        }
    }
    return false;
}

void oamr_zd_backend_enable_outputs(oamr_zd_pwm_encoder_backend_t *backend, bool enabled,
                                    uint64_t now_us)
{
    if (backend != NULL && backend->configured) {
        uint8_t w;
        oamr_zd_output_enable(&backend->out, enabled, now_us);
        backend->st.outputs_enabled = backend->out.enabled;
        backend->st.output_state = backend->out.state;
        /* A confirmed disable ends the driven interval: time spent at zero
         * output is not "driven with no edge" (T4). An unconfirmed disable
         * keeps it, so a wheel that may still be powered stays checked. */
        for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
            if (!enabled && backend->out.confirmed_valid[w] &&
                backend->out.confirmed[w].compare == 0u) {
                backend->driven[w] = false;
            }
        }
    }
}

oamr_status_t oamr_zd_backend_rearm_outputs(oamr_zd_pwm_encoder_backend_t *backend,
                                            uint64_t now_us)
{
    oamr_status_t s;
    if (backend == NULL || !backend->configured) {
        return OAMR_STATUS_INVALID;
    }
    s = oamr_zd_output_rearm(&backend->out, now_us);
    if (s == OAMR_STATUS_OK) {
        uint8_t w;
        for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
            backend->st.suspect[w] = 0u;
            backend->st.valid[w] = false;
            backend->was_valid[w] = false;
            backend->driven[w] = false;
            oamr_zd_quad_reseed(&backend->quad[w]);
            oamr_zd_wheel_reset(&backend->wheel[w]);
        }
    }
    backend->st.outputs_enabled = backend->out.enabled;
    backend->st.output_state = backend->out.state;
    return s;
}

bool oamr_zd_command_fresh(uint64_t timeout_us, uint64_t command_us, uint64_t now_us)
{
    if (command_us == 0u || now_us < command_us) {
        return false;
    }
    return (now_us - command_us) < timeout_us;
}

const oamr_zd_backend_status_t *oamr_zd_backend_status(
    const oamr_zd_pwm_encoder_backend_t *backend)
{
    return (backend != NULL) ? &backend->st : NULL;
}

const oamr_drive_backend_ops_t oamr_zd_pwm_encoder_ops = {
    .profile = OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER,
    .name = "zd_pwm_encoder",
    .init = zd_init,
    .configure = zd_configure,
    .poll = zd_poll,
    .set_wheel_velocities = zd_set,
    .read_state = zd_read_state,
    .read_odometry_counts = zd_counts,
    .pop_fault = zd_pop_fault,
};

/* SPDX-License-Identifier: MIT */
/* Option B readiness and feedback plausibility (RC2-F03, defects B2):
 *   - the app-init result is reported, never ignored;
 *   - encoder readiness and output readiness are reported apart, with the
 *     encoder source, observation freshness, output state and permit;
 *   - a flat count while the output is driven latches ENCODER_SUSPECT with
 *     its cause, holds the wheel output at zero and needs the rearm.
 * The suspect window used here is the test fixture value below, not a tuned
 * value. */
#include "oamr/zd_app.h"

#include "test_harness.h"

#include <math.h>
#include <string.h>

#define FIXTURE_SUSPECT_WINDOW_US 300000u /* test fixture, 15 control ticks */
#define FIXTURE_STALL_OFF_US 10000000u    /* isolates the older no-edge check */

static oamr_zd_app_t app;
static oamr_zd_test_provider_t prov;
static oamr_drive_safety_hooks_t hooks;
static oamr_zd_output_log_t flog; /* fault adapter's own log */
static uint64_t now;

/* plant: wheel moves with the logged output unless frozen */
static double pos[2];
static bool frozen[2];
static bool fail_disable;
static uint32_t raw_or[2]; /* bits forced into the raw value (width anomaly) */

static const oamr_zd_wheel_out_t *pins(uint8_t w)
{
    return app.real_output ? &flog.state[w] : &app.log.state[w];
}

static bool read_counter(void *ctx, uint8_t w, uint32_t *raw)
{
    int64_t p;
    (void)ctx;
    p = (int64_t)floor(pos[w]);
    if (w == 0u) {
        p = -p; /* left encoder inverted in the lab config */
        *raw = (uint32_t)((uint64_t)p & 0xFFFFu) | raw_or[0];
    } else {
        *raw = (uint32_t)(uint64_t)p | raw_or[1];
    }
    return true;
}

static void plant(double dt)
{
    uint8_t w;
    for (w = 0u; w < 2u; ++w) {
        const oamr_zd_wheel_out_t *o = pins(w);
        double sign = (o->dir == OAMR_ZD_DIR_FWD) ? 1.0 : ((o->dir == OAMR_ZD_DIR_REV) ? -1.0 : 0.0);
        double rpm;
        if (w == 1u) {
            sign = -sign;
        }
        rpm = sign * (double)o->compare / 1000.0 * 1023.0 / 9.3;
        if (!frozen[w]) {
            pos[w] += rpm / 60.0 * 1024.0 * dt;
        }
    }
}

static bool fa_apply(void *ctx, uint8_t wheel, oamr_zd_dir_t dir, uint32_t compare,
                     uint32_t period, uint64_t t)
{
    oamr_zd_output_ops_t l = oamr_zd_output_log_ops(&flog);
    (void)ctx;
    return l.apply(l.ctx, wheel, dir, compare, period, t);
}

static bool fa_disable(void *ctx, uint64_t t)
{
    oamr_zd_output_ops_t l = oamr_zd_output_log_ops(&flog);
    (void)ctx;
    if (fail_disable) {
        return false;
    }
    return l.disable_all(l.ctx, t);
}

static oamr_status_t setup_with(bool provider, bool real_fault_adapter)
{
    oamr_zd_output_ops_t ops = {fa_apply, fa_disable, NULL, NULL};
    oamr_status_t s;
    (void)memset(pos, 0, sizeof(pos));
    (void)memset(frozen, 0, sizeof(frozen));
    (void)memset(raw_or, 0, sizeof(raw_or));
    pos[0] = 4000.0;
    pos[1] = 900.0;
    oamr_zd_output_log_init(&flog);
    now = 1000u;
    (void)memset(&prov, 0, sizeof(prov));
    (void)memset(&hooks, 0, sizeof(hooks));
    prov.app = &app;
    prov.timeout_us = OAMR_ZD_LAB_COMMAND_TIMEOUT_US;
    prov.enable_outputs = true;
    oamr_zd_test_provider_hooks(&prov, &hooks);
    s = oamr_zd_app_init(&app, read_counter, NULL, real_fault_adapter ? &ops : NULL, 1000u,
                         provider ? &hooks : NULL, now);
    oamr_zd_app_set_encoder_source(&app, OAMR_ZD_ENC_SOURCE_FAKE, true);
    return s;
}

static void run(uint32_t ticks, bool cmd, double v)
{
    uint32_t i;
    for (i = 0u; i < ticks; ++i) {
        now += 20000u;
        plant(0.02);
        if (cmd) {
            oamr_zd_app_host_activity(&app, now);
            (void)oamr_zd_app_cmd_vel(&app, v, 0, 0, 0, 0, 0, now);
        }
        (void)oamr_zd_app_tick(&app, now);
    }
}

/* ---- defect 3: readiness ---- */
static void init_result_reported(void)
{
    oamr_zd_readiness_t r;
    fail_disable = true;
    CHECK(setup_with(true, true) == OAMR_STATUS_ERROR);
    fail_disable = false;
    CHECK(app.init_status == OAMR_STATUS_ERROR);
    run(5u, true, 0.2);
    oamr_zd_app_readiness(&app, now, &r);
    CHECK(!r.app_init_ok);
    CHECK(r.output_state == OAMR_ZD_OUT_NOT_READY);
    CHECK(!r.outputs_enabled);
    /* Encoders are still observable on the bench with the output not ready. */
    CHECK(r.encoder_source == OAMR_ZD_ENC_SOURCE_FAKE && r.encoder_source_ready);
    CHECK(r.observation_fresh[0] && r.observation_fresh[1]);
    CHECK(r.encoders_ready);
    CHECK(app.backend.st.output_state == OAMR_ZD_OUT_NOT_READY);
    CHECK((oamr_drive_control_status(&app.ctl)->inhibit & OAMR_DRIVE_INHIBIT_CONFIG) != 0u);
}

static void readiness_fields_apart(void)
{
    oamr_zd_readiness_t r;
    oamr_zd_debug_t d;
    /* No provider: the board image today. */
    CHECK(setup_with(false, false) == OAMR_STATUS_OK);
    run(3u, false, 0.0);
    oamr_zd_app_readiness(&app, now, &r);
    CHECK(r.app_init_ok);
    CHECK(r.encoders_ready);
    CHECK(r.output_state == OAMR_ZD_OUT_READY);
    CHECK(!r.output_real); /* no-output adapter */
    CHECK(!r.outputs_enabled);
    CHECK(!r.permit_present && !r.permit_granted);
    oamr_zd_app_debug(&app, &d);
    CHECK(d.ready.app_init_ok && d.ready.encoders_ready && !d.ready.permit_present);
    /* Source not declared: never ready. */
    oamr_zd_app_set_encoder_source(&app, OAMR_ZD_ENC_SOURCE_NONE, true);
    oamr_zd_app_readiness(&app, now, &r);
    CHECK(!r.encoder_source_ready && !r.encoders_ready);
    /* Real source with timers not configured. */
    oamr_zd_app_set_encoder_source(&app, OAMR_ZD_ENC_SOURCE_REAL, false);
    oamr_zd_app_readiness(&app, now, &r);
    CHECK(r.encoder_source == OAMR_ZD_ENC_SOURCE_REAL && !r.encoders_ready);
    /* Freshness: no sample for 3 periods. */
    oamr_zd_app_set_encoder_source(&app, OAMR_ZD_ENC_SOURCE_FAKE, true);
    oamr_zd_app_readiness(&app, now + 60000u, &r);
    CHECK(!r.observation_fresh[0] && !r.observation_fresh[1] && !r.encoders_ready);
    CHECK(r.observation_age_us[0] == 60000u);
    /* With the test provider: permit present and granted while driving. */
    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    run(20u, true, 0.2);
    oamr_zd_app_readiness(&app, now, &r);
    CHECK(r.permit_present && r.permit_granted && r.outputs_enabled);
}

static void never_sampled_is_not_fresh(void)
{
    oamr_zd_readiness_t r;
    CHECK(setup_with(false, false) == OAMR_STATUS_OK);
    oamr_zd_app_readiness(&app, now, &r);
    CHECK(r.observation_age_us[0] == UINT64_MAX && !r.observation_fresh[0]);
    CHECK(!r.encoders_ready);
}

/* ---- defect 4: feedback plausibility ---- */
static void flat_count_while_driven_is_suspect(void)
{
    uint8_t w;
    for (w = 0u; w < 2u; ++w) {
        uint32_t i;
        oamr_zd_readiness_t r;
        uint32_t faults_before;
        CHECK(setup_with(true, false) == OAMR_STATUS_OK);
        app.backend.cfg.encoder_suspect_window_us = FIXTURE_SUSPECT_WINDOW_US;
        app.backend.cfg.stall_window_us = FIXTURE_STALL_OFF_US;
        run(40u, true, 0.2);
        CHECK(app.backend.st.suspect[w] == 0u);
        faults_before = prov.faults;
        frozen[w] = true; /* jam or disconnected: count stays flat */
        /* Not before the window. */
        run(FIXTURE_SUSPECT_WINDOW_US / 20000u - 2u, true, 0.2);
        CHECK(app.backend.st.suspect[w] == 0u);
        run(4u, true, 0.2);
        CHECK((app.backend.st.suspect[w] & OAMR_ZD_SUSPECT_NO_EDGE) != 0u);
        CHECK(app.backend.st.suspect[1u - w] == 0u);
        CHECK(prov.faults > faults_before);
        /* Output held at zero; stays so while the command continues. */
        for (i = 0u; i < 30u; ++i) {
            run(1u, true, 0.2);
            CHECK(pins(w)->compare == 0u);
        }
        oamr_zd_app_readiness(&app, now, &r);
        CHECK(r.encoder_suspect[w] == OAMR_ZD_SUSPECT_NO_EDGE);
        CHECK(!r.encoders_ready);
        /* Unfreezing does not clear it: rearm needed. */
        frozen[w] = false;
        run(20u, true, 0.2);
        CHECK(app.backend.st.suspect[w] != 0u && pins(w)->compare == 0u);
        CHECK(oamr_zd_backend_rearm_outputs(&app.backend, now) == OAMR_STATUS_OK);
        CHECK(app.backend.st.suspect[w] == 0u);
        run(40u, true, 0.2);
        CHECK(pins(w)->compare != 0u);
        CHECK(app.backend.st.suspect[w] == 0u);
    }
}

static void standstill_not_driven_is_not_suspect(void)
{
    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    app.backend.cfg.encoder_suspect_window_us = FIXTURE_SUSPECT_WINDOW_US;
    frozen[0] = true;
    frozen[1] = true;
    run(100u, true, 0.0); /* zero command: no output, a flat count is fine */
    CHECK(app.backend.st.suspect[0] == 0u && app.backend.st.suspect[1] == 0u);
    run(100u, false, 0.0); /* no command at all */
    CHECK(app.backend.st.suspect[0] == 0u && app.backend.st.suspect[1] == 0u);
}

static void jump_and_wrap_anomaly_are_suspect(void)
{
    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    run(20u, true, 0.2);
    pos[1] += 5000.0; /* above max_delta_counts in one sample */
    run(1u, true, 0.2);
    CHECK(app.backend.st.suspect[1] == OAMR_ZD_SUSPECT_JUMP);
    CHECK(app.backend.quad[1].jumps == 1u);
    /* Left is a 16-bit timer: a raw value with bits above 16 is impossible. */
    raw_or[0] = 0x10000u;
    run(1u, true, 0.2);
    CHECK((app.backend.st.suspect[0] & OAMR_ZD_SUSPECT_WRAP_ANOMALY) != 0u);
    raw_or[0] = 0u;
    CHECK(oamr_zd_backend_rearm_outputs(&app.backend, now) == OAMR_STATUS_OK);
    CHECK(app.backend.st.suspect[0] == 0u && app.backend.st.suspect[1] == 0u);
}

static void suspect_window_validated(void)
{
    oamr_zd_backend_config_t c;
    oamr_zd_output_log_t l;
    oamr_zd_lab_backend_config(&c);
    oamr_zd_output_log_init(&l);
    c.output = oamr_zd_output_log_ops(&l);
    c.read_counter = read_counter;
    c.pwm_period = 1000u;
    CHECK(oamr_zd_backend_config_valid(&c));
    c.encoder_suspect_window_us = 0u;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c.encoder_suspect_window_us = c.control_period_us; /* below two periods */
    CHECK(!oamr_zd_backend_config_valid(&c));
}

/* ---- fix3.4: no-feedback (stall) supervisor ---- */
static void tick_at(uint64_t t, double v)
{
    plant((double)(t - now) * 1e-6);
    now = t;
    oamr_zd_app_host_activity(&app, now);
    (void)oamr_zd_app_cmd_vel(&app, v, 0, 0, 0, 0, 0, now);
    (void)oamr_zd_app_tick(&app, now);
}

/* Frozen from the start: returns the time of the first non-zero output. */
static uint64_t first_drive(double v)
{
    uint32_t i;
    for (i = 0u; i < 20u; ++i) {
        run(1u, true, v);
        if (pins(0)->compare != 0u || pins(1)->compare != 0u) {
            return now;
        }
    }
    return 0u;
}

static void stall_window_boundary_to_the_microsecond(void)
{
    uint64_t t0;
    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    frozen[0] = frozen[1] = true;
    t0 = first_drive(0.05);
    CHECK(t0 != 0u);
    tick_at(t0 + 180000u, 0.05);
    tick_at(t0 + 199999u, 0.05);
    CHECK(!app.backend.st.stall_latched && app.backend.out.enabled);
    CHECK(app.backend.st.suspect[0] == 0u && app.backend.st.suspect[1] == 0u);
    tick_at(t0 + 200000u, 0.05);
    CHECK(app.backend.st.stall_latched && app.backend.st.stalls == 1u);
    CHECK(!app.backend.out.enabled);
    CHECK(pins(0)->compare == 0u && pins(1)->compare == 0u);
    CHECK(pins(0)->dir == OAMR_ZD_DIR_NONE && pins(1)->dir == OAMR_ZD_DIR_NONE);
    CHECK(app.backend.st.suspect[0] == OAMR_ZD_SUSPECT_STALL);
    CHECK(app.backend.st.suspect[1] == OAMR_ZD_SUSPECT_STALL);
    CHECK(app.backend.wheel[0].pid.integral == 0.0f && app.backend.wheel[1].pid.integral == 0.0f);
}

static void stall_latch_holds_until_rearm(void)
{
    uint32_t i;
    bool drove = false;
    stall_window_boundary_to_the_microsecond();
    frozen[0] = frozen[1] = false;
    for (i = 0u; i < 20u; ++i) {
        run(1u, true, 0.05);
        CHECK(pins(0)->compare == 0u && pins(1)->compare == 0u);
    }
    oamr_zd_backend_enable_outputs(&app.backend, true, now);
    CHECK(!app.backend.out.enabled);
    CHECK(oamr_zd_backend_rearm_outputs(&app.backend, now) == OAMR_STATUS_OK);
    CHECK(!app.backend.st.stall_latched && app.backend.st.suspect[0] == 0u);
    for (i = 0u; i < 100u; ++i) {
        run(1u, true, 0.05);
        drove = drove || pins(0)->compare != 0u;
    }
    CHECK(drove && !app.backend.st.stall_latched && app.backend.st.stalls == 1u);
}

/* Progress starts over from where it was seen; a wheel moving the wrong way
 * or one sample step above the burst limit is not progress. */
static void stall_progress_wrong_sign_and_burst(void)
{
    uint64_t t0;
    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    frozen[0] = frozen[1] = true;
    t0 = first_drive(0.05);
    pos[0] += 2.0; /* left: two counts robot-forward */
    pos[1] -= 2.0; /* right: two counts the wrong way */
    tick_at(t0 + 100000u, 0.05);
    tick_at(t0 + 200000u, 0.05);
    CHECK(app.backend.st.stall_latched);
    CHECK(app.backend.st.suspect[0] == 0u && app.backend.st.suspect[1] == OAMR_ZD_SUSPECT_STALL);
    /* The wheel that moved is neutral too, in the same tick. */
    CHECK(!app.backend.out.enabled && pins(0)->compare == 0u && pins(1)->compare == 0u);

    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    frozen[0] = frozen[1] = true;
    t0 = first_drive(0.05);
    pos[0] += 2.0;
    pos[1] += 2.0;
    tick_at(t0 + 100000u, 0.05); /* progress on both: the window restarts here */
    tick_at(t0 + 299999u, 0.05);
    CHECK(!app.backend.st.stall_latched);
    tick_at(t0 + 300000u, 0.05);
    CHECK(app.backend.st.stall_latched);

    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    frozen[0] = frozen[1] = true;
    t0 = first_drive(0.05);
    pos[0] += 64.0; /* at the burst limit: progress */
    pos[1] += 65.0; /* above it: not progress */
    tick_at(t0 + 100000u, 0.05);
    tick_at(t0 + 200000u, 0.05);
    CHECK(app.backend.st.suspect[0] == 0u && app.backend.st.suspect[1] == OAMR_ZD_SUSPECT_STALL);
    CHECK(app.backend.st.stall_bursts[0] == 0u && app.backend.st.stall_bursts[1] == 1u);
    CHECK(app.backend.quad[1].jumps == 0u);
}

/* Evidence first sampled after the window expired cannot renew it: the
 * boundary sample still counts, a later one trips (Astra fix3.5 check). */
static bool late_progress_trips(uint64_t sampled_after_us)
{
    uint64_t t0;
    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    frozen[0] = frozen[1] = true;
    t0 = first_drive(0.05);
    tick_at(t0 + 100000u, 0.05);
    pos[0] += 2.0; /* both wheels: two counts robot-forward */
    pos[1] += 2.0;
    tick_at(t0 + sampled_after_us, 0.05);
    if (app.backend.st.stall_latched) {
        CHECK(app.backend.st.suspect[0] == OAMR_ZD_SUSPECT_STALL);
        CHECK(app.backend.st.suspect[1] == OAMR_ZD_SUSPECT_STALL);
        CHECK(!app.backend.out.enabled && pins(0)->compare == 0u && pins(1)->compare == 0u);
    }
    return app.backend.st.stall_latched;
}

static void late_feedback_cannot_renew_an_expired_window(void)
{
    uint64_t t0;
    CHECK(!late_progress_trips(199999u));
    CHECK(!late_progress_trips(200000u));
    CHECK(late_progress_trips(200001u));
    CHECK(late_progress_trips(200500u));
    CHECK(late_progress_trips(219999u));
    /* A disable ends the window: the request after re-enable starts afresh. */
    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    frozen[0] = frozen[1] = true;
    t0 = first_drive(0.05);
    tick_at(t0 + 100000u, 0.05);
    oamr_zd_backend_enable_outputs(&app.backend, false, now);
    now += 500000u;
    oamr_zd_backend_enable_outputs(&app.backend, true, now);
    pos[0] += 2.0;
    pos[1] += 2.0;
    tick_at(now + 20000u, 0.05);
    CHECK(!app.backend.st.stall_latched && app.backend.out.enabled);
}

/* At or below the deadband a target is zero demand: never driven. */
static void stall_deadband_is_zero_demand(void)
{
    uint32_t i;
    bool drove = false;
    CHECK(setup_with(true, false) == OAMR_STATUS_OK);
    frozen[0] = frozen[1] = true;
    app.backend.cfg.stall_deadband_rpm = 19.2f; /* 0.2 m/s = 19.1 rpm */
    for (i = 0u; i < 50u; ++i) {
        run(1u, true, 0.2);
        drove = drove || pins(0)->compare != 0u || pins(1)->compare != 0u;
    }
    CHECK(!drove && !app.backend.st.stall_latched && app.backend.out.enabled);
    app.backend.cfg.stall_deadband_rpm = 19.0f;
    for (i = 0u; i < 5u; ++i) {
        run(1u, true, 0.2);
        drove = drove || pins(0)->compare != 0u;
    }
    CHECK(drove);
}

static void stall_config_validated(void)
{
    oamr_zd_backend_config_t c;
    oamr_zd_output_log_t l;
    oamr_zd_lab_backend_config(&c);
    oamr_zd_output_log_init(&l);
    c.output = oamr_zd_output_log_ops(&l);
    c.read_counter = read_counter;
    c.pwm_period = 1000u;
    CHECK(c.stall_window_us == 200000u && c.stall_deadband_rpm == 0.1f);
    CHECK(c.stall_progress_counts == 2u && c.stall_burst_counts == 64u);
    CHECK(oamr_zd_backend_config_valid(&c));
    c.stall_window_us = 2u * c.control_period_us;
    CHECK(oamr_zd_backend_config_valid(&c));
    c.stall_window_us = 2u * c.control_period_us - 1u;
    CHECK(!oamr_zd_backend_config_valid(&c));
    oamr_zd_lab_backend_config(&c);
    c.output = oamr_zd_output_log_ops(&l);
    c.read_counter = read_counter;
    c.pwm_period = 1000u;
    c.stall_deadband_rpm = -0.1f;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c.stall_deadband_rpm = NAN;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c.stall_deadband_rpm = 0.0f;
    CHECK(oamr_zd_backend_config_valid(&c));
    c.stall_progress_counts = 0u;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c.stall_progress_counts = 2u;
    c.stall_burst_counts = 1u;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c.stall_burst_counts = 2u;
    CHECK(oamr_zd_backend_config_valid(&c));
    c.stall_burst_counts = 0x80000000u;
    CHECK(!oamr_zd_backend_config_valid(&c));
}

int main(void)
{
    RUN(init_result_reported);
    RUN(readiness_fields_apart);
    RUN(never_sampled_is_not_fresh);
    RUN(flat_count_while_driven_is_suspect);
    RUN(standstill_not_driven_is_not_suspect);
    RUN(jump_and_wrap_anomaly_are_suspect);
    RUN(suspect_window_validated);
    RUN(stall_window_boundary_to_the_microsecond);
    RUN(stall_latch_holds_until_rearm);
    RUN(stall_progress_wrong_sign_and_burst);
    RUN(late_feedback_cannot_renew_an_expired_window);
    RUN(stall_deadband_is_zero_demand);
    RUN(stall_config_validated);
    return TEST_END();
}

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

int main(void)
{
    RUN(init_result_reported);
    RUN(readiness_fields_apart);
    RUN(never_sampled_is_not_fresh);
    RUN(flat_count_while_driven_is_suspect);
    RUN(standstill_not_driven_is_not_suspect);
    RUN(jump_and_wrap_anomaly_are_suspect);
    RUN(suspect_window_validated);
    return TEST_END();
}

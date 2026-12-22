/* SPDX-License-Identifier: MIT */
/* Option B end to end on the host: drive core + zd_pwm_encoder backend +
 * no-output adapter, with a simple wheel plant that reads what the outputs
 * would show (the log state) and turns it into encoder counts. Injected
 * clock throughout. The plant is a test model, not a ZBLD model. */
#include "oamr/zd_app.h"

#include "test_harness.h"

#include <math.h>
#include <string.h>

static oamr_zd_app_t app;
static oamr_zd_test_provider_t prov;
static oamr_drive_safety_hooks_t hooks;
static uint64_t now;

/* ---- plant ---- */
static double wheel_rpm[2];  /* physical, robot-forward positive */
static double wheel_pos[2];  /* counts, robot-forward positive */
static bool counter_fail;
static bool plant_frozen;

static bool read_counter(void *ctx, uint8_t w, uint32_t *raw)
{
    int64_t p;
    (void)ctx;
    if (counter_fail) {
        return false;
    }
    p = (int64_t)floor(wheel_pos[w]);
    /* Left encoder mounted inverted (lab config): raw falls going forward. */
    if (w == 0u) {
        p = -p;
    }
    *raw = (w == 0u) ? (uint32_t)((uint64_t)p & 0xFFFFu) : (uint32_t)(uint64_t)p;
    return true;
}

static void plant_step(double dt_s)
{
    uint8_t w;
    for (w = 0u; w < 2u; ++w) {
        const oamr_zd_wheel_out_t *o = &app.log.state[w];
        double duty = (double)o->compare / 1000.0;
        double sign = 0.0;
        double target;
        if (o->dir == OAMR_ZD_DIR_FWD) {
            sign = 1.0;
        } else if (o->dir == OAMR_ZD_DIR_REV) {
            sign = -1.0;
        }
        /* Right motor mounted mirrored (lab config MOTOR2_INV). */
        if (w == 1u) {
            sign = -sign;
        }
        /* 9.3 PWM per rpm open loop, minus a stiction band. */
        target = sign * duty * 1023.0 / 9.3;
        if (fabs(target) < 2.0) {
            target = 0.0;
        }
        if (plant_frozen) {
            target = 0.0;
        }
        wheel_rpm[w] += (target - wheel_rpm[w]) * 0.3;
        wheel_pos[w] += wheel_rpm[w] / 60.0 * 1024.0 * dt_s;
    }
}

static void setup(bool with_provider)
{
    (void)memset(wheel_rpm, 0, sizeof(wheel_rpm));
    (void)memset(wheel_pos, 0, sizeof(wheel_pos));
    wheel_pos[0] = 12345.0; /* arbitrary power-on counter */
    wheel_pos[1] = 777.0;
    counter_fail = false;
    plant_frozen = false;
    now = 1000u;
    (void)memset(&prov, 0, sizeof(prov));
    (void)memset(&hooks, 0, sizeof(hooks));
    prov.app = &app;
    prov.timeout_us = OAMR_ZD_LAB_COMMAND_TIMEOUT_US;
    prov.enable_outputs = true;
    oamr_zd_test_provider_hooks(&prov, &hooks);
    CHECK(oamr_zd_app_init(&app, read_counter, NULL, NULL, 1000u,
                           with_provider ? &hooks : NULL, now) == OAMR_STATUS_OK);
}

static void run(uint32_t ticks, bool keep_command, double v, double w)
{
    uint32_t i;
    for (i = 0u; i < ticks; ++i) {
        now += 20000u;
        plant_step(0.02);
        if (keep_command) {
            oamr_zd_app_host_activity(&app, now);
            (void)oamr_zd_app_cmd_vel(&app, v, 0, 0, 0, 0, w, now);
        }
        CHECK(oamr_zd_app_tick(&app, now) == OAMR_STATUS_OK);
    }
}

static const oamr_drive_status_t *st(void)
{
    return oamr_drive_control_status(&app.ctl);
}

/* ---- tests ---- */
static void boots_valid_and_disabled(void)
{
    setup(true);
    CHECK(st()->mismatch == OAMR_DRIVE_MISMATCH_NONE);
    CHECK(app.backend.configured);
    CHECK(!app.backend.out.enabled);
    CHECK(app.log.by_event[OAMR_ZD_EVT_BOOT] == 1u);
    CHECK(app.drive_cfg.geometry.track_m == 0.46f);
    /* CMD-VEL-TIMEOUT (decisions register, 20 Dec 2026): 200 ms. */
    CHECK(OAMR_ZD_LAB_COMMAND_TIMEOUT_US == 200000u);
    CHECK(app.backend_cfg.command_timeout_us == 200000u);
    CHECK(oamr_zd_backend_status(&app.backend)->command_timeout_us == 200000u);
    /* Stage 1 bench limits approved 14 Dec 2026; ceiling and reject bounds unchanged. */
    CHECK(app.drive_cfg.limits.max_linear_mps == 0.30f);
    CHECK(app.drive_cfg.limits.max_angular_rps == 0.6f);
    CHECK(app.drive_cfg.limits.max_wheel_rim_mps == 0.45f);
    CHECK(app.drive_cfg.limits.linear_accel_mps2 == 0.3f);
    CHECK(app.drive_cfg.limits.linear_decel_mps2 == 0.5f);
    CHECK(app.drive_cfg.limits.angular_accel_rps2 == 1.0f);
    CHECK(app.drive_cfg.limits.angular_decel_rps2 == 1.5f);
    CHECK(OAMR_LINEAR_CEILING_MPS == 0.5f);
    CHECK(OAMR_ZD_CMD_MAX_ABS_LINEAR_MPS == 2.0 && OAMR_ZD_CMD_MAX_ABS_ANGULAR_RPS == 10.0);
}

static void no_provider_never_drives(void)
{
    setup(false);
    run(100u, true, 0.3, 0.0);
    CHECK((st()->inhibit & OAMR_DRIVE_INHIBIT_NO_PROVIDER) != 0u);
    CHECK(st()->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(app.log.state[0].compare == 0u && app.log.state[1].compare == 0u);
    CHECK(app.log.by_event[OAMR_ZD_EVT_APPLY] > 0u);
    CHECK(app.backend.st.target_rpm[0] == 0.0f);
}

static void forward_command(void)
{
    double v_expected = 0.2;
    setup(true);
    run(150u, true, v_expected, 0.0);
    CHECK(st()->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    CHECK(app.log.state[0].dir == OAMR_ZD_DIR_FWD);
    CHECK(app.log.state[1].dir == OAMR_ZD_DIR_REV); /* mirrored motor */
    CHECK(fabs(wheel_rpm[0] - 19.1) < 2.0);         /* 0.2 m/s on 0.2 m */
    CHECK(fabs(wheel_rpm[1] - 19.1) < 2.0);
    CHECK(st()->measured_valid);
    CHECK(fabsf(st()->measured.linear_mps - 0.2f) < 0.03f);
    CHECK(st()->pose.x_m > 0.3);
    CHECK(fabs(st()->pose.y_m) < 0.05);
    CHECK(app.log.both_dirs_seen == 0u);
}

static void reverse_command(void)
{
    setup(true);
    run(150u, true, -0.2, 0.0);
    CHECK(wheel_rpm[0] < -15.0 && wheel_rpm[1] < -15.0);
    CHECK(st()->pose.x_m < -0.3);
}

static void rotation_command(void)
{
    setup(true);
    run(150u, true, 0.0, 0.5);
    CHECK(wheel_rpm[0] < -5.0 && wheel_rpm[1] > 5.0);
    CHECK(st()->pose.yaw_rad > 0.5);
    CHECK(fabs(st()->pose.x_m) < 0.05);
}

static void zero_command_coasts(void)
{
    setup(true);
    run(100u, true, 0.2, 0.0);
    run(50u, true, 0.0, 0.0);
    CHECK(app.log.state[0].compare == 0u && app.log.state[1].compare == 0u);
    CHECK(app.log.state[0].dir == OAMR_ZD_DIR_NONE);
    CHECK(fabs(wheel_rpm[0]) < 0.5);
}

static void direction_reversal_passes_neutral(void)
{
    setup(true);
    run(100u, true, 0.2, 0.0);
    run(100u, true, -0.2, 0.0);
    /* The rate limiter ramps through zero, so the outputs pass NONE either
     * by the ramp or by the adapter's forced neutral; never FWD and REV. */
    CHECK(app.log.both_dirs_seen == 0u);
    CHECK(wheel_rpm[0] < -15.0);
}

static void timeout_boundary_injected_clock(void)
{
    uint64_t t0;
    CHECK(!oamr_zd_command_fresh(200000u, 0u, 5u));
    CHECK(oamr_zd_command_fresh(200000u, 1000u, 1000u));
    CHECK(oamr_zd_command_fresh(200000u, 1000u, 200999u));
    CHECK(!oamr_zd_command_fresh(200000u, 1000u, 201000u));
    CHECK(!oamr_zd_command_fresh(200000u, 1000u, 999u)); /* clock back */
    setup(true);
    run(50u, true, 0.2, 0.0);
    t0 = now;
    /* Last command at t0. 9 ticks later (180 ms): fresh, still driving. */
    run(9u, false, 0.0, 0.0);
    CHECK(now - t0 == 180000u);
    CHECK(st()->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    CHECK(app.log.by_event[OAMR_ZD_EVT_CMD_STALE] == 0u);
    /* Tick at exactly 200 ms: stale, zero targets, one STALE log entry. */
    run(1u, false, 0.0, 0.0);
    CHECK(now - t0 == 200000u);
    CHECK((st()->inhibit & OAMR_DRIVE_INHIBIT_COMMAND) != 0u);
    CHECK(st()->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(app.log.by_event[OAMR_ZD_EVT_CMD_STALE] == 1u);
    CHECK(app.log.state[0].compare == 0u && app.log.state[1].compare == 0u);
    run(20u, false, 0.0, 0.0);
    CHECK(app.log.by_event[OAMR_ZD_EVT_CMD_STALE] == 1u); /* once per command */
}

static void malformed_commands_logged_and_ignored(void)
{
    setup(true);
    CHECK(oamr_zd_app_cmd_vel(&app, NAN, 0, 0, 0, 0, 0, 10u) == OAMR_ZD_CMD_REJECTED_NONFINITE);
    CHECK(oamr_zd_app_cmd_vel(&app, 0, 0, 0, 0, 0, INFINITY, 11u) ==
          OAMR_ZD_CMD_REJECTED_NONFINITE);
    CHECK(oamr_zd_app_cmd_vel(&app, 2.5, 0, 0, 0, 0, 0, 12u) == OAMR_ZD_CMD_REJECTED_RANGE);
    CHECK(oamr_zd_app_cmd_vel(&app, 0, 0, 0, 0, 0, -11.0, 13u) == OAMR_ZD_CMD_REJECTED_RANGE);
    CHECK(oamr_zd_app_cmd_vel(&app, 0.1, 0.1, 0, 0, 0, 0, 14u) ==
          OAMR_ZD_CMD_REJECTED_HOLONOMIC);
    CHECK(app.log.by_event[OAMR_ZD_EVT_CMD_REJECTED] == 5u);
    CHECK(app.n.cmd_rejected == 5u && app.n.cmd_accepted == 0u);
    CHECK(st()->command_us == 0u);
    /* In range but above the Stage 1 limit: accepted and clamped. */
    CHECK(oamr_zd_app_cmd_vel(&app, 1.5, 0, 0, 0, 0, 0, 20u) == OAMR_ZD_CMD_ACCEPTED);
    run(100u, true, 1.5, 0.0);
    CHECK(st()->clamped > 0u);
    CHECK(fabsf(st()->limited.linear_mps - 0.30f) < 1e-4f);
    CHECK(fabsf(app.backend.st.target_rpm[0] - 28.65f) < 0.2f); /* 0.30 m/s = 28.6 rpm */
    CHECK(fabs(wheel_rpm[0]) < 31.0);
}

static void stage1_rate_limits(void)
{
    float before;
    setup(true);
    /* 20 ms ticks. Linear: +0.006 m/s (0.3 m/s2) up to 0.30 m/s, -0.010 m/s (0.5 m/s2). */
    run(5u, true, 0.3, 0.0);
    before = st()->limited.linear_mps;
    run(1u, true, 0.3, 0.0);
    CHECK(fabsf(st()->limited.linear_mps - before - 0.006f) < 1e-4f);
    run(60u, true, 0.3, 0.0);
    CHECK(fabsf(st()->limited.linear_mps - 0.30f) < 1e-4f);
    before = st()->limited.linear_mps;
    run(1u, true, 0.0, 0.0);
    CHECK(fabsf(before - st()->limited.linear_mps - 0.010f) < 1e-4f);
    run(40u, true, 0.0, 0.0);
    CHECK(fabsf(st()->limited.linear_mps) < 1e-6f);
    /* Yaw, 1.0 rad/s requested: +0.02 rad/s (1.0 rad/s2) up to 0.6 rad/s,
     * -0.03 rad/s (1.5 rad/s2). */
    run(5u, true, 0.0, 1.0);
    before = st()->limited.angular_rps;
    run(1u, true, 0.0, 1.0);
    CHECK(fabsf(st()->limited.angular_rps - before - 0.02f) < 1e-4f);
    run(40u, true, 0.0, 1.0);
    CHECK(fabsf(st()->limited.angular_rps - 0.6f) < 1e-4f);
    before = st()->limited.angular_rps;
    run(1u, true, 0.0, 0.0);
    CHECK(fabsf(before - st()->limited.angular_rps - 0.03f) < 1e-4f);
    /* Both at their limits: outer rim 0.30 + 0.6 * 0.23 = 0.438 m/s, under the
     * 0.45 m/s rim limit, so the turn is not rescaled. */
    run(60u, true, 0.3, 0.6);
    CHECK(fabsf(st()->limited.linear_mps - 0.30f) < 1e-4f);
    CHECK(fabsf(st()->limited.angular_rps - 0.6f) < 1e-4f);
    CHECK(st()->wheel_scaled == 0u);
}

static void reconnect_logged(void)
{
    setup(true);
    oamr_zd_app_host_link(&app, true, 100u);
    oamr_zd_app_host_link(&app, true, 150u); /* no edge, no entry */
    oamr_zd_app_host_link(&app, false, 200u);
    oamr_zd_app_host_link(&app, true, 300u);
    CHECK(app.log.by_event[OAMR_ZD_EVT_HOST_UP] == 2u);
    CHECK(app.log.by_event[OAMR_ZD_EVT_HOST_DOWN] == 1u);
    /* Commands after a reconnect drive again; nothing resumes by itself. */
    run(20u, false, 0.0, 0.0);
    CHECK(st()->state == OAMR_DRIVE_STATE_DISABLED);
    run(50u, true, 0.2, 0.0);
    CHECK(st()->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
}

static void counter_failure_invalidates_feedback(void)
{
    setup(true);
    run(50u, true, 0.2, 0.0);
    counter_fail = true;
    run(2u, true, 0.2, 0.0);
    CHECK((st()->inhibit & OAMR_DRIVE_INHIBIT_FEEDBACK) != 0u);
    CHECK(st()->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(prov.faults >= 1u);
    CHECK(app.log.state[0].compare == 0u);
    counter_fail = false;
    run(50u, true, 0.2, 0.0);
    CHECK(st()->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
}

static void odometry_first_sample_and_large_dt(void)
{
    setup(true);
    /* First tick: counters seeded from an arbitrary power-on value; the pose
     * must not jump. */
    run(1u, false, 0.0, 0.0);
    CHECK(st()->pose.x_m == 0.0 && st()->pose.y_m == 0.0);
    run(3u, false, 0.0, 0.0);
    CHECK(fabs(st()->pose.x_m) < 1e-9);
    /* Large dt: no tick for 2 s while the wheels are pushed 100 counts
     * (below the jump limit): integrated exactly once. */
    wheel_pos[0] += 100.0;
    wheel_pos[1] += 100.0;
    now += 2000000u;
    CHECK(oamr_zd_app_tick(&app, now) == OAMR_STATUS_OK);
    CHECK(fabs(st()->pose.x_m - 100.0 / 1024.0 * 3.14159265 * 0.2) < 1e-3);
    /* A jump above the limit is dropped, not integrated. */
    wheel_pos[0] += 5000.0;
    wheel_pos[1] += 5000.0;
    now += 20000u;
    CHECK(oamr_zd_app_tick(&app, now) == OAMR_STATUS_OK);
    CHECK(st()->pose.x_m < 0.1);
    CHECK(app.backend.quad[0].jumps == 1u && app.backend.quad[1].jumps == 1u);
}

static void odometry_expires_with_feedback_and_recovers_without_a_jump(void)
{
    oamr_zd_odom_t o;
    float recovered_x;
    setup(true);
    run(150u, true, 0.2, 0.0);
    oamr_zd_app_odom(&app, &o);
    CHECK(o.valid && o.x_m > 0.2);

    counter_fail = true;
    run(1u, true, 0.2, 0.0);
    oamr_zd_app_odom(&app, &o);
    CHECK(!o.valid);

    counter_fail = false;
    run(3u, true, 0.2, 0.0);
    oamr_zd_app_odom(&app, &o);
    CHECK(o.valid);
    recovered_x = o.x_m;

    app.backend.st.suspect[0] = OAMR_ZD_SUSPECT_NO_EDGE;
    run(1u, true, 0.2, 0.0);
    oamr_zd_app_odom(&app, &o);
    CHECK(!o.valid);

    CHECK(oamr_zd_backend_rearm_outputs(&app.backend, now) == OAMR_STATUS_OK);
    run(3u, true, 0.2, 0.0);
    oamr_zd_app_odom(&app, &o);
    CHECK(o.valid);
    CHECK(fabs(o.x_m - recovered_x) < 0.05);
}

static void tune_and_cal_topics(void)
{
    float cal[80];
    uint32_t i;
    setup(true);
    CHECK(oamr_zd_app_tune(&app, 3.0, 0.2, 0.05, 1.1, 8.0, 50.0) == OAMR_STATUS_OK);
    CHECK(app.backend.wheel[0].pid.kp == 3.0f);
    CHECK(app.backend.wheel[1].cfg.tuning.output_gain == 1.1f);
    CHECK(app.backend.wheel[0].cfg.tuning.output_gain == 1.0f);
    CHECK(app.backend.wheel[0].cfg.tuning.kff == 8.0f);
    CHECK(app.backend.wheel[1].cfg.tuning.dither_amp == 50.0f);
    /* angular.x/y <= 0 leave gain and kff alone (legacy). */
    CHECK(oamr_zd_app_tune(&app, 3.0, 0.2, 0.05, 0.0, -1.0, 0.0) == OAMR_STATUS_OK);
    CHECK(app.backend.wheel[1].cfg.tuning.output_gain == 1.1f);
    CHECK(app.backend.wheel[0].cfg.tuning.dither_amp == 0.0f);
    CHECK(oamr_zd_app_tune(&app, NAN, 0, 0, 0, 0, 0) == OAMR_STATUS_INVALID);
    CHECK(oamr_zd_app_tune(&app, 1.0, -0.1, 0, 0, 0, 0) == OAMR_STATUS_INVALID);
    CHECK(oamr_zd_app_tune(&app, 1.0, 0.1, 0, 3.0, 0, 0) == OAMR_STATUS_INVALID);
    CHECK(app.backend.wheel[0].pid.kp == 3.0f);
    for (i = 0u; i < 80u; ++i) {
        cal[i] = 1.0f;
    }
    CHECK(oamr_zd_app_enc_cal(&app, cal, 71u) == OAMR_STATUS_INVALID);
    cal[40] = 3.0f;
    CHECK(oamr_zd_app_enc_cal(&app, cal, 72u) == OAMR_STATUS_INVALID);
    CHECK(!app.backend.wheel[0].cal.loaded); /* left half not loaded either */
    cal[40] = 1.1f;
    CHECK(oamr_zd_app_enc_cal(&app, cal, 80u) == OAMR_STATUS_OK);
    CHECK(app.backend.wheel[1].cal.table[4] == 1.1f);
    CHECK(app.n.cal_accepted == 1u && app.n.cal_rejected == 2u);
}

static void debug_telemetry(void)
{
    oamr_zd_debug_t d;
    oamr_zd_odom_t o;
    setup(true);
    run(100u, true, 0.2, 0.0);
    oamr_zd_app_debug(&app, &d);
    oamr_zd_app_odom(&app, &o);
    CHECK(fabsf(d.wheel[0].target_rpm - 19.1f) < 0.2f);
    CHECK(fabsf(d.wheel[1].target_rpm - 19.1f) < 0.2f);
    CHECK(d.wheel[0].measured_rpm > 15.0f);
    CHECK(d.wheel[0].counts > 500);
    CHECK(d.pwm[0] > 0.0f);
    CHECK(o.valid && o.x_m > 0.2 && o.stamp_us == now);
}

static void loop_cadence_reported(void)
{
    setup(true);
    run(10u, true, 0.1, 0.0);
    CHECK(app.backend.st.late_steps == 0u);
    now += 40000u;
    CHECK(oamr_zd_app_tick(&app, now) == OAMR_STATUS_OK);
    CHECK(app.backend.st.late_steps == 1u);
}

static void bad_backend_config_inhibits(void)
{
    oamr_zd_backend_config_t c;
    oamr_zd_pwm_encoder_backend_t b;
    oamr_drive_control_t ctl;
    oamr_drive_control_config_t dc;
    oamr_drive_backend_t be = {&oamr_zd_pwm_encoder_ops, &b};
    oamr_zd_output_log_t l;
    (void)memset(&c, 0, sizeof(c));
    (void)memset(&b, 0, sizeof(b));
    oamr_zd_lab_backend_config(&c);
    oamr_zd_lab_drive_config(&dc);
    oamr_zd_output_log_init(&l);
    c.output = oamr_zd_output_log_ops(&l);
    c.read_counter = read_counter;
    c.pwm_period = 1000u;
    CHECK(oamr_zd_backend_config_valid(&c));
    c.wheel[1].tuning.pwm_max = 255.0f;
    CHECK(!oamr_zd_backend_config_valid(&c));
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &dc, be, &c, NULL,
                                  0u) == OAMR_STATUS_OK);
    CHECK(oamr_drive_control_status(&ctl)->mismatch == OAMR_DRIVE_MISMATCH_BACKEND_CONFIG);
    CHECK(oamr_drive_control_tick(&ctl, 20000u) == OAMR_STATUS_OK);
    CHECK((oamr_drive_control_status(&ctl)->inhibit & OAMR_DRIVE_INHIBIT_CONFIG) != 0u);
}

int main(void)
{
    RUN(boots_valid_and_disabled);
    RUN(no_provider_never_drives);
    RUN(forward_command);
    RUN(reverse_command);
    RUN(rotation_command);
    RUN(zero_command_coasts);
    RUN(direction_reversal_passes_neutral);
    RUN(timeout_boundary_injected_clock);
    RUN(malformed_commands_logged_and_ignored);
    RUN(stage1_rate_limits);
    RUN(reconnect_logged);
    RUN(counter_failure_invalidates_feedback);
    RUN(odometry_first_sample_and_large_dt);
    RUN(odometry_expires_with_feedback_and_recovers_without_a_jump);
    RUN(tune_and_cal_topics);
    RUN(debug_telemetry);
    RUN(loop_cadence_reported);
    RUN(bad_backend_config_inhibits);
    return TEST_END();
}

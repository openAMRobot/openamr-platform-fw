/* SPDX-License-Identifier: MIT */
/* Option B: per-wheel controller (estimator, PID anti-windup, feedforward,
 * dither, ripple table, input rejection). */
#include "oamr/zd_lab_config.h"
#include "oamr/zd_wheel_ctrl.h"

#include "test_harness.h"

#include <math.h>
#include <string.h>

static oamr_zd_wheel_t w;

static oamr_zd_wheel_config_t lab(void)
{
    oamr_zd_backend_config_t b;
    (void)memset(&b, 0, sizeof(b));
    oamr_zd_lab_backend_config(&b);
    return b.wheel[0];
}

static bool near(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void config_validation(void)
{
    oamr_zd_wheel_config_t c = lab();
    CHECK(oamr_zd_wheel_config_valid(&c));
    c.counts_per_rev = 0.0f;
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_INVALID);
    CHECK(oamr_zd_wheel_step(&w, 10.0f, 0.0f) == 0.0f);
    c = lab();
    c.tuning.kp = NAN;
    CHECK(!oamr_zd_wheel_config_valid(&c));
    c = lab();
    c.tuning.output_gain = 2.5f;
    CHECK(!oamr_zd_wheel_config_valid(&c));
    c = lab();
    c.max_target_rpm = INFINITY;
    CHECK(!oamr_zd_wheel_config_valid(&c));
}

static void estimator_constant_speed(void)
{
    oamr_zd_vel_est_t e;
    int32_t c = 0;
    uint64_t t = 0u;
    float rpm = 0.0f;
    int i;
    oamr_zd_vel_est_reset(&e);
    /* 60 rpm at 1024 counts/rev = 1024 counts/s = 20.48 counts per 20 ms. */
    for (i = 0; i < 50; ++i) {
        c = (int32_t)((double)i * 20.48);
        t = (uint64_t)i * 20000u;
        rpm = oamr_zd_vel_est_update(&e, c, t, 1024.0f, 12u, 200000u);
    }
    CHECK(near(rpm, 60.0f, 3.5f));
}

static void estimator_low_speed_uses_wider_window(void)
{
    oamr_zd_vel_est_t e;
    float rpm = 0.0f;
    int i;
    oamr_zd_vel_est_reset(&e);
    /* 1 count per 20 ms = 2.93 rpm; one tick alone would be noisy. */
    for (i = 0; i < 40; ++i) {
        rpm = oamr_zd_vel_est_update(&e, i, (uint64_t)i * 20000u, 1024.0f, 12u, 200000u);
    }
    CHECK(near(rpm, 2.93f, 0.1f));
}

static void estimator_reverse_and_clock_back(void)
{
    oamr_zd_vel_est_t e;
    float rpm = 0.0f;
    int i;
    oamr_zd_vel_est_reset(&e);
    for (i = 0; i < 20; ++i) {
        rpm = oamr_zd_vel_est_update(&e, -i * 20, (uint64_t)i * 20000u, 1024.0f, 12u, 200000u);
    }
    CHECK(rpm < -50.0f);
    /* A clock going back must not produce a wild value. */
    rpm = oamr_zd_vel_est_update(&e, -400, 1000u, 1024.0f, 12u, 200000u);
    CHECK(isfinite(rpm));
}

static void pid_saturates_and_antiwindup(void)
{
    oamr_zd_pid_t p;
    float out = 0.0f;
    int i;
    oamr_zd_pid_init(&p, -1023.0f, 1023.0f, 2.0f, 0.1f, 0.1f);
    for (i = 0; i < 500; ++i) {
        out = oamr_zd_pid_compute(&p, 60.0f, 0.0f); /* stalled wheel */
    }
    CHECK(out == 1023.0f);
    CHECK(p.saturations > 0u);
    /* Back-calculation keeps the integral at the level that just saturates:
     * kp*e + ki*I <= max + kd*de. No windup to thousands. */
    CHECK(p.integral * 0.1 + 2.0 * 60.0 <= 1023.0 + 1.0);
    /* When the error reverses the output leaves saturation at once. */
    out = oamr_zd_pid_compute(&p, 60.0f, 120.0f);
    CHECK(out < 1023.0f);
    oamr_zd_pid_reset(&p);
    CHECK(p.integral == 0.0 && p.prev_error == 0.0);
}

static void pid_negative_saturation(void)
{
    oamr_zd_pid_t p;
    float out = 0.0f;
    int i;
    oamr_zd_pid_init(&p, -1023.0f, 1023.0f, 2.0f, 0.1f, 0.0f);
    for (i = 0; i < 500; ++i) {
        out = oamr_zd_pid_compute(&p, -60.0f, 0.0f);
    }
    CHECK(out == -1023.0f);
    CHECK(p.integral > -12000.0);
}

static void feedforward_sign_and_deadband(void)
{
    oamr_zd_wheel_config_t c = lab();
    CHECK(near(oamr_zd_feedforward(&c.tuning, 10.0f), 7.87f * 10.0f + 21.0f, 1e-3f));
    CHECK(near(oamr_zd_feedforward(&c.tuning, -10.0f), -7.87f * 10.0f - 21.0f, 1e-3f));
    CHECK(oamr_zd_feedforward(&c.tuning, 0.005f) == 0.0f);
}

static void zero_command_is_zero_output_and_resets(void)
{
    oamr_zd_wheel_config_t c = lab();
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    (void)oamr_zd_wheel_step(&w, 30.0f, 0.0f);
    CHECK(w.pid.integral != 0.0);
    CHECK(oamr_zd_wheel_step(&w, 0.0f, 5.0f) == 0.0f);
    CHECK(w.pid.integral == 0.0);
}

static void forward_and_reverse_sign(void)
{
    oamr_zd_wheel_config_t c = lab();
    c.tuning.dither_amp = 0.0f;
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    CHECK(oamr_zd_wheel_step(&w, 30.0f, 30.0f) > 0.0f);
    oamr_zd_wheel_reset(&w);
    CHECK(oamr_zd_wheel_step(&w, -30.0f, -30.0f) < 0.0f);
}

static void output_clamped_to_pwm_max(void)
{
    oamr_zd_wheel_config_t c = lab();
    float pwm = 0.0f;
    int i;
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    /* One step from rest: ff 556 + PID 299 = 855, below the clamp. */
    pwm = oamr_zd_wheel_step(&w, 68.0f, -68.0f);
    CHECK(pwm < 1023.0f && !w.dbg.saturated);
    /* Wheel held at -68 rpm: the integral pushes the sum past the clamp. */
    for (i = 0; i < 30; ++i) {
        pwm = oamr_zd_wheel_step(&w, 68.0f, -68.0f);
    }
    CHECK(pwm == 1023.0f);
    CHECK(w.dbg.saturated);
}

static void nonfinite_and_out_of_range_targets_rejected(void)
{
    oamr_zd_wheel_config_t c = lab();
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    CHECK(oamr_zd_wheel_step(&w, NAN, 0.0f) == 0.0f);
    CHECK(oamr_zd_wheel_step(&w, INFINITY, 0.0f) == 0.0f);
    CHECK(oamr_zd_wheel_step(&w, -INFINITY, 0.0f) == 0.0f);
    CHECK(oamr_zd_wheel_step(&w, 68.5f, 0.0f) == 0.0f); /* above 80 x 0.85 */
    CHECK(w.targets_rejected == 4u);
    CHECK(oamr_zd_wheel_step(&w, 10.0f, NAN) == 0.0f); /* unusable feedback */
}

static void dither_only_at_low_speed(void)
{
    oamr_zd_wheel_config_t c = lab();
    float a;
    float b;
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    /* Lower dither to avoid hitting the reverse-prevention clamp. */
    c.tuning.dither_amp = 20.0f;
    CHECK(oamr_zd_wheel_set_tuning(&w, &c.tuning) == OAMR_STATUS_OK);
    a = oamr_zd_wheel_step(&w, 5.0f, 5.0f);
    b = oamr_zd_wheel_step(&w, 5.0f, 5.0f);
    CHECK(near(fabsf(a - b), 2.0f * 20.0f, 1.0f));
    oamr_zd_wheel_reset(&w);
    a = oamr_zd_wheel_step(&w, 20.0f, 20.0f);
    b = oamr_zd_wheel_step(&w, 20.0f, 20.0f);
    CHECK(near(a, b, 0.5f));
    CHECK(w.dbg.dither == 0.0f);
}

static void output_never_reverses_against_target(void)
{
    oamr_zd_wheel_config_t c = lab();
    float pwm = 0.0f;
    int i;
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    /* Forward target with a much faster measured wheel: PID pulls negative.
     * It may reach zero, but must not request reverse. */
    for (i = 0; i < 40; ++i) {
        pwm = oamr_zd_wheel_step(&w, 5.0f, 30.0f);
        CHECK(pwm >= 0.0f);
    }
    oamr_zd_wheel_reset(&w);
    for (i = 0; i < 40; ++i) {
        pwm = oamr_zd_wheel_step(&w, -5.0f, -30.0f);
        CHECK(pwm <= 0.0f);
    }
}

static void tuning_validated_as_a_whole(void)
{
    oamr_zd_wheel_config_t c = lab();
    oamr_zd_tuning_t t = c.tuning;
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    t.kp = 3.0f;
    t.ki = -0.1f;
    CHECK(oamr_zd_wheel_set_tuning(&w, &t) == OAMR_STATUS_INVALID);
    CHECK(w.cfg.tuning.kp == 2.0f);
    t.ki = 0.2f;
    CHECK(oamr_zd_wheel_set_tuning(&w, &t) == OAMR_STATUS_OK);
    CHECK(w.pid.kp == 3.0f && w.pid.ki == 0.2f);
}

static void ripple_table_load_and_apply(void)
{
    oamr_zd_wheel_config_t c = lab();
    float tab[OAMR_ZD_CAL_BINS];
    uint32_t i;
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    for (i = 0u; i < OAMR_ZD_CAL_BINS; ++i) {
        tab[i] = 1.0f;
    }
    tab[0] = 1.25f;
    tab[35] = 0.8f;
    CHECK(oamr_zd_wheel_load_cal(&w, tab, OAMR_ZD_CAL_BINS) == OAMR_STATUS_OK);
    CHECK(near(oamr_zd_cal_apply(&w.cal, 50.0f, 0, 1024.0f), 40.0f, 1e-3f));
    CHECK(near(oamr_zd_cal_apply(&w.cal, 40.0f, 1023, 1024.0f), 50.0f, 1e-3f));
    CHECK(near(oamr_zd_cal_apply(&w.cal, 40.0f, -1, 1024.0f), 50.0f, 1e-3f));
    CHECK(near(oamr_zd_cal_apply(&w.cal, 50.0f, 1024 * 7, 1024.0f), 40.0f, 1e-3f));
    tab[3] = NAN;
    CHECK(oamr_zd_wheel_load_cal(&w, tab, OAMR_ZD_CAL_BINS) == OAMR_STATUS_INVALID);
    tab[3] = 2.5f;
    CHECK(oamr_zd_wheel_load_cal(&w, tab, OAMR_ZD_CAL_BINS) == OAMR_STATUS_INVALID);
    CHECK(oamr_zd_wheel_load_cal(&w, tab, 10u) == OAMR_STATUS_INVALID);
    CHECK(w.cal.table[0] == 1.25f); /* previous table kept */
    oamr_zd_wheel_clear_cal(&w);
    CHECK(oamr_zd_cal_apply(&w.cal, 50.0f, 0, 1024.0f) == 50.0f);
}

static void no_edge_reads_as_stopped(void)
{
    oamr_zd_wheel_config_t c = lab();
    float rpm;
    int i;
    CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
    for (i = 0; i < 10; ++i) {
        (void)oamr_zd_wheel_measure(&w, i * 20, 0u, (uint64_t)i * 20000u);
    }
    rpm = oamr_zd_wheel_measure(&w, 180, 149999u, 200000u);
    CHECK(rpm > 0.0f);
    rpm = oamr_zd_wheel_measure(&w, 180, 150000u, 220000u);
    CHECK(rpm == 0.0f);
}

/* T2: a forward step across the signed 32-bit counter boundary is +1 count,
 * not -2^32: estimator, PID integral and PWM equal the same motion from 0. */
static void sign_boundary_crossing_matches_motion_from_zero(void)
{
    static const int32_t seeds[3] = {INT32_MAX - 200, INT32_MIN + 5, -150};
    oamr_zd_wheel_config_t c = lab();
    oamr_zd_wheel_t ref;
    int s;
    int i;
    for (s = 0; s < 3; ++s) {
        bool same = true;
        CHECK(oamr_zd_wheel_init(&w, &c) == OAMR_STATUS_OK);
        CHECK(oamr_zd_wheel_init(&ref, &c) == OAMR_STATUS_OK);
        for (i = 0; i < 30; ++i) {
            const int32_t moved = i * 20; /* 60 rpm forward */
            const int32_t pos = (int32_t)((uint32_t)seeds[s] + (uint32_t)moved);
            const uint64_t t = (uint64_t)i * 20000u;
            const float m = oamr_zd_wheel_measure(&w, pos, 0u, t);
            const float mr = oamr_zd_wheel_measure(&ref, moved, 0u, t);
            const float p = oamr_zd_wheel_step(&w, 40.0f, m);
            const float pr = oamr_zd_wheel_step(&ref, 40.0f, mr);
            if (!near(m, mr, 1e-3f) || !near(p, pr, 1e-3f) ||
                fabs(w.pid.integral - ref.pid.integral) > 1e-6) {
                same = false;
            }
        }
        CHECK(same);
        CHECK(near(w.dbg.raw_rpm, 60.0f, 3.5f));
    }
}

int main(void)
{
    RUN(config_validation);
    RUN(estimator_constant_speed);
    RUN(estimator_low_speed_uses_wider_window);
    RUN(estimator_reverse_and_clock_back);
    RUN(pid_saturates_and_antiwindup);
    RUN(pid_negative_saturation);
    RUN(feedforward_sign_and_deadband);
    RUN(zero_command_is_zero_output_and_resets);
    RUN(forward_and_reverse_sign);
    RUN(output_clamped_to_pwm_max);
    RUN(nonfinite_and_out_of_range_targets_rejected);
    RUN(dither_only_at_low_speed);
    RUN(output_never_reverses_against_target);
    RUN(tuning_validated_as_a_whole);
    RUN(ripple_table_load_and_apply);
    RUN(no_edge_reads_as_stopped);
    RUN(sign_boundary_crossing_matches_motion_from_zero);
    return TEST_END();
}

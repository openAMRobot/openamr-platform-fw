/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Ported from boards/teensy_4_0/linorobot2_overlay (src/firmware.ino,
 * lib/pid/pid.cpp), derived from linorobot2_hardware, Copyright (c) 2021 Juan
 * Miguel Jimeno, Apache License 2.0. Modified by OpenAMRobot (2026); see
 * oamr/zd_wheel_ctrl.h and THIRD_PARTY_NOTICES.md.
 */
#include "oamr/zd_wheel_ctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool finite_nonneg(float v)
{
    return isfinite(v) && v >= 0.0f;
}

bool oamr_zd_tuning_valid(const oamr_zd_tuning_t *t)
{
    return t != NULL && finite_nonneg(t->kp) && finite_nonneg(t->ki) && finite_nonneg(t->kd) &&
           finite_nonneg(t->kff) && finite_nonneg(t->ff_offset) && finite_nonneg(t->dither_amp) &&
           finite_nonneg(t->dither_below_rpm) && isfinite(t->pwm_max) && t->pwm_max > 0.0f &&
           t->pwm_max <= 65535.0f && isfinite(t->output_gain) && t->output_gain > 0.0f &&
           t->output_gain <= 2.0f && t->ff_offset <= t->pwm_max && t->dither_amp <= t->pwm_max;
}

bool oamr_zd_wheel_config_valid(const oamr_zd_wheel_config_t *c)
{
    return c != NULL && isfinite(c->counts_per_rev) && c->counts_per_rev >= 1.0f &&
           c->counts_per_rev <= 1.0e6f && c->vel_window_counts > 0u &&
           c->vel_max_age_us > 0u && c->no_edge_stop_us > 0u && isfinite(c->max_target_rpm) &&
           c->max_target_rpm > 0.0f && oamr_zd_tuning_valid(&c->tuning);
}

/* ---- velocity estimator (overlay VelEstimator) ---- */
/* Counts are a wrapping 32-bit accumulator (zd_quadrature.c): the signed
 * modular difference, as in diff_odometry.c, without signed overflow. A
 * forward step from INT32_MAX to INT32_MIN is +1 (T2). */
static int64_t count_delta(int32_t now, int32_t before)
{
    uint32_t diff = (uint32_t)now - (uint32_t)before;
    if (diff <= (uint32_t)INT32_MAX) {
        return (int64_t)diff;
    }
    return -(int64_t)(~diff) - 1;
}

void oamr_zd_vel_est_reset(oamr_zd_vel_est_t *est)
{
    if (est != NULL) {
        (void)memset(est, 0, sizeof(*est));
    }
}

float oamr_zd_vel_est_update(oamr_zd_vel_est_t *est, int32_t count, uint64_t now_us,
                             float counts_per_rev, uint32_t window_counts, uint64_t max_age_us)
{
    float rpm;
    int64_t found = -1;
    uint32_t i;

    if (est == NULL || !(counts_per_rev > 0.0f)) {
        return 0.0f;
    }
    rpm = est->last_rpm;
    /* Walk back from the newest sample until the window holds enough counts
     * or the look-back cap is reached (keeping at least one sample). */
    for (i = 0u; i < est->n; ++i) {
        uint32_t j = (est->head + OAMR_ZD_VEL_BUF - i) % OAMR_ZD_VEL_BUF;
        int64_t dc;
        if (now_us < est->tus[j]) {
            break; /* clock went back: ignore older history */
        }
        if ((now_us - est->tus[j]) > max_age_us && found >= 0) {
            break;
        }
        found = (int64_t)j;
        dc = count_delta(count, est->cnt[j]);
        if (dc >= (int64_t)window_counts || -dc >= (int64_t)window_counts) {
            break;
        }
    }
    if (found >= 0) {
        int64_t dc = count_delta(count, est->cnt[(uint32_t)found]);
        uint64_t dt = now_us - est->tus[(uint32_t)found];
        if (dt > 0u) {
            rpm = (float)(((double)dc / (double)counts_per_rev) / ((double)dt / 60000000.0));
        }
    }
    est->head = (est->n == 0u) ? 0u : (est->head + 1u) % OAMR_ZD_VEL_BUF;
    est->cnt[est->head] = count;
    est->tus[est->head] = now_us;
    if (est->n < OAMR_ZD_VEL_BUF) {
        est->n += 1u;
    }
    est->last_rpm = rpm;
    return rpm;
}

/* ---- PID with back-calculation anti-windup (overlay lib/pid/pid.cpp) ---- */
void oamr_zd_pid_init(oamr_zd_pid_t *pid, float min_val, float max_val, float kp, float ki,
                      float kd)
{
    if (pid == NULL) {
        return;
    }
    (void)memset(pid, 0, sizeof(*pid));
    pid->min_val = min_val;
    pid->max_val = max_val;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

float oamr_zd_pid_compute(oamr_zd_pid_t *pid, float setpoint, float measured)
{
    double error;
    double out;

    if (pid == NULL) {
        return 0.0f;
    }
    error = (double)setpoint - (double)measured;
    pid->derivative = error - pid->prev_error;
    pid->integral += error;
    out = ((double)pid->kp * error) + ((double)pid->ki * pid->integral) +
          ((double)pid->kd * pid->derivative);
    if (out > (double)pid->max_val) {
        if (pid->ki > 1e-6f) {
            pid->integral -= (out - (double)pid->max_val) / (double)pid->ki;
        }
        out = (double)pid->max_val;
        pid->saturations += 1u;
    } else if (out < (double)pid->min_val) {
        if (pid->ki > 1e-6f) {
            pid->integral -= (out - (double)pid->min_val) / (double)pid->ki;
        }
        out = (double)pid->min_val;
        pid->saturations += 1u;
    }
    if (setpoint == 0.0f && error == 0.0) {
        pid->integral = 0.0;
        pid->derivative = 0.0;
    }
    pid->prev_error = error;
    return (float)out;
}

void oamr_zd_pid_reset(oamr_zd_pid_t *pid)
{
    if (pid != NULL) {
        pid->integral = 0.0;
        pid->derivative = 0.0;
        pid->prev_error = 0.0;
    }
}

/* ---- feedforward (overlay feedforward()) ---- */
float oamr_zd_feedforward(const oamr_zd_tuning_t *t, float target_rpm)
{
    if (t == NULL) {
        return 0.0f;
    }
    if (target_rpm > 0.01f) {
        return t->kff * target_rpm + t->ff_offset;
    }
    if (target_rpm < -0.01f) {
        return t->kff * target_rpm - t->ff_offset;
    }
    return 0.0f;
}

/* ---- ripple table (overlay calib_rpm()) ---- */
float oamr_zd_cal_apply(const oamr_zd_cal_t *cal, float rpm, int32_t position,
                        float counts_per_rev)
{
    int64_t cpr;
    int64_t pos;
    uint32_t bin;
    float r;

    if (cal == NULL || !cal->loaded || !(counts_per_rev >= 1.0f)) {
        return rpm;
    }
    cpr = (int64_t)counts_per_rev;
    pos = (((int64_t)position % cpr) + cpr) % cpr;
    bin = (uint32_t)((pos * (int64_t)OAMR_ZD_CAL_BINS) / cpr);
    if (bin >= OAMR_ZD_CAL_BINS) {
        bin = OAMR_ZD_CAL_BINS - 1u;
    }
    r = cal->table[bin];
    return (r > 0.05f) ? (rpm / r) : rpm;
}

/* ---- wheel ---- */
static void apply_tuning(oamr_zd_wheel_t *w)
{
    const oamr_zd_tuning_t *t = &w->cfg.tuning;
    w->pid.kp = t->kp;
    w->pid.ki = t->ki;
    w->pid.kd = t->kd;
    w->pid.min_val = -t->pwm_max;
    w->pid.max_val = t->pwm_max;
}

oamr_status_t oamr_zd_wheel_init(oamr_zd_wheel_t *wheel, const oamr_zd_wheel_config_t *config)
{
    if (wheel == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(wheel, 0, sizeof(*wheel));
    wheel->dither_sign = 1;
    if (!oamr_zd_wheel_config_valid(config)) {
        return OAMR_STATUS_INVALID;
    }
    wheel->cfg = *config;
    oamr_zd_pid_init(&wheel->pid, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    apply_tuning(wheel);
    wheel->configured = true;
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_zd_wheel_set_tuning(oamr_zd_wheel_t *wheel, const oamr_zd_tuning_t *tuning)
{
    if (wheel == NULL || !wheel->configured || !oamr_zd_tuning_valid(tuning)) {
        return OAMR_STATUS_INVALID;
    }
    wheel->cfg.tuning = *tuning;
    apply_tuning(wheel);
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_zd_wheel_load_cal(oamr_zd_wheel_t *wheel, const float *table, uint32_t n)
{
    uint32_t i;
    if (wheel == NULL) {
        return OAMR_STATUS_INVALID;
    }
    if (table == NULL || n != OAMR_ZD_CAL_BINS) {
        wheel->cal.rejected += 1u;
        return OAMR_STATUS_INVALID;
    }
    for (i = 0u; i < n; ++i) {
        if (!isfinite(table[i]) || table[i] < OAMR_ZD_CAL_MIN || table[i] > OAMR_ZD_CAL_MAX) {
            wheel->cal.rejected += 1u;
            return OAMR_STATUS_INVALID;
        }
    }
    (void)memcpy(wheel->cal.table, table, sizeof(wheel->cal.table));
    wheel->cal.loaded = true;
    wheel->cal.loads += 1u;
    return OAMR_STATUS_OK;
}

void oamr_zd_wheel_clear_cal(oamr_zd_wheel_t *wheel)
{
    if (wheel != NULL) {
        wheel->cal.loaded = false;
    }
}

float oamr_zd_wheel_measure(oamr_zd_wheel_t *wheel, int32_t position, uint64_t no_edge_us,
                            uint64_t now_us)
{
    float raw;
    if (wheel == NULL || !wheel->configured) {
        return 0.0f;
    }
    raw = oamr_zd_vel_est_update(&wheel->est, position, now_us, wheel->cfg.counts_per_rev,
                                 wheel->cfg.vel_window_counts, wheel->cfg.vel_max_age_us);
    if (no_edge_us >= wheel->cfg.no_edge_stop_us) {
        /* No edge for longer than the stop window: the wheel is stopped
         * (legacy encoder.h: 150 ms without an edge reads as stopped). */
        raw = 0.0f;
        wheel->est.last_rpm = 0.0f;
    }
    wheel->dbg.raw_rpm = raw;
    wheel->dbg.measured_rpm =
        oamr_zd_cal_apply(&wheel->cal, raw, position, wheel->cfg.counts_per_rev);
    return wheel->dbg.measured_rpm;
}

void oamr_zd_wheel_reset(oamr_zd_wheel_t *wheel)
{
    if (wheel != NULL) {
        oamr_zd_pid_reset(&wheel->pid);
    }
}

float oamr_zd_wheel_step(oamr_zd_wheel_t *wheel, float target_rpm, float measured_rpm)
{
    const oamr_zd_tuning_t *t;
    float ff;
    float pid;
    float dither = 0.0f;
    float pwm;
    float limit;

    if (wheel == NULL || !wheel->configured) {
        return 0.0f;
    }
    t = &wheel->cfg.tuning;
    wheel->dbg.ff = 0.0f;
    wheel->dbg.pid = 0.0f;
    wheel->dbg.dither = 0.0f;
    wheel->dbg.saturated = false;
    if (!isfinite(target_rpm) || fabsf(target_rpm) > wheel->cfg.max_target_rpm) {
        wheel->targets_rejected += 1u;
        target_rpm = 0.0f;
    }
    wheel->dbg.target_rpm = target_rpm;
    if (!isfinite(measured_rpm) || target_rpm == 0.0f) {
        /* Zero command or unusable feedback: coast at 0 PWM, PID reset. */
        oamr_zd_pid_reset(&wheel->pid);
        wheel->dbg.pwm = 0.0f;
        return 0.0f;
    }
    ff = oamr_zd_feedforward(t, target_rpm);
    pid = oamr_zd_pid_compute(&wheel->pid, target_rpm, measured_rpm);
    wheel->dither_sign = -wheel->dither_sign;
    if (t->dither_amp > 0.0f && fabsf(target_rpm) > 0.1f &&
        fabsf(target_rpm) < t->dither_below_rpm) {
        dither = (float)wheel->dither_sign * t->dither_amp;
    }
    pwm = (ff + pid + dither) * t->output_gain;
    /* Never reverse against the commanded direction. Dither or PID may
     * reduce the drive to zero, but must not reverse-plug the motor. */
    if ((target_rpm > 0.0f && pwm < 0.0f) || (target_rpm < 0.0f && pwm > 0.0f)) {
        pwm = 0.0f;
    }
    limit = t->pwm_max;
    if (pwm > limit) {
        pwm = limit;
        wheel->dbg.saturated = true;
    } else if (pwm < -limit) {
        pwm = -limit;
        wheel->dbg.saturated = true;
    }
    wheel->dbg.ff = ff;
    wheel->dbg.pid = pid;
    wheel->dbg.dither = dither;
    wheel->dbg.pwm = pwm;
    return pwm;
}

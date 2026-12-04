/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Per-wheel speed controller of Option B (ZBLD speed input, AS5040 feedback).
 *
 * Ported from the deployed Teensy linorobot2 overlay of this repository
 * (boards/teensy_4_0/linorobot2_overlay: src/firmware.ino moveBase(),
 * feedforward(), VelEstimator, calib_rpm(); lib/pid/pid.cpp with back-
 * calculation anti-windup), which derives from linorobot2_hardware,
 * Copyright (c) 2021 Juan Miguel Jimeno, Apache License 2.0. Modified by
 * OpenAMRobot (2026): C11, injected clock, explicit configuration, input
 * validation, no-edge handling. See THIRD_PARTY_NOTICES.md.
 *
 * Units are the legacy ones on purpose, so the legacy tuning values can be
 * used as starting references: speeds in wheel rpm, output in "PWM units" of
 * a pwm_max-step scale (legacy: 10 bits, 1023). The output adapter turns a
 * signed PWM value into a duty fraction and a direction.
 *
 * Portable: no HAL, no registers, no clock of its own.
 */
#ifndef OAMR_ZD_WHEEL_CTRL_H
#define OAMR_ZD_WHEEL_CTRL_H

#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_ZD_VEL_BUF 32u
#define OAMR_ZD_CAL_BINS 36u /* legacy ENC_CAL_NBINS */
/* Legacy plausibility band of a ripple-table entry (overlay ENC_CAL_MIN/MAX). */
#define OAMR_ZD_CAL_MIN 0.5f
#define OAMR_ZD_CAL_MAX 2.0f

typedef struct {
    float kp;
    float ki;
    float kd;
    float kff;            /* PWM per rpm of target */
    float ff_offset;      /* PWM added in the direction of motion (stiction) */
    float dither_amp;     /* PWM, sign flips every tick; 0 = off */
    float dither_below_rpm; /* dither only for 0.1 < |target| < this */
    float pwm_max;        /* PWM scale, > 0 (legacy 1023) */
    float output_gain;    /* per-wheel PWM scale, legacy MOTOR2_GAIN; (0, 2] */
} oamr_zd_tuning_t;

typedef struct {
    float counts_per_rev;      /* encoder counts per wheel revolution (x4), > 0 */
    uint32_t vel_window_counts; /* estimator window, legacy 12 */
    uint64_t vel_max_age_us;   /* estimator look-back cap, legacy 200 ms */
    uint64_t no_edge_stop_us;  /* no edge for this long reads as 0 rpm */
    float max_target_rpm;      /* |target| above this is rejected (out of range) */
    oamr_zd_tuning_t tuning;
} oamr_zd_wheel_config_t;

/* Small-window velocity estimator (overlay VelEstimator). */
typedef struct {
    int32_t cnt[OAMR_ZD_VEL_BUF];
    uint64_t tus[OAMR_ZD_VEL_BUF];
    uint32_t head;
    uint32_t n;
    float last_rpm;
} oamr_zd_vel_est_t;

/* PID with back-calculation anti-windup (overlay lib/pid/pid.cpp). */
typedef struct {
    float min_val;
    float max_val;
    float kp;
    float ki;
    float kd;
    double integral;
    double derivative;
    double prev_error;
    uint32_t saturations;
} oamr_zd_pid_t;

typedef struct {
    bool loaded;
    float table[OAMR_ZD_CAL_BINS]; /* measured/true ratio per angle bin */
    uint32_t loads;
    uint32_t rejected;
} oamr_zd_cal_t;

typedef struct {
    float target_rpm;
    float raw_rpm;      /* estimator output */
    float measured_rpm; /* after the ripple table */
    float ff;
    float pid;
    float dither;
    float pwm;          /* signed, after clamp and output gain */
    bool saturated;
} oamr_zd_wheel_debug_t;

typedef struct {
    oamr_zd_wheel_config_t cfg;
    bool configured;
    oamr_zd_vel_est_t est;
    oamr_zd_pid_t pid;
    oamr_zd_cal_t cal;
    int dither_sign;
    oamr_zd_wheel_debug_t dbg;
    uint32_t targets_rejected;
} oamr_zd_wheel_t;

bool oamr_zd_tuning_valid(const oamr_zd_tuning_t *tuning);
bool oamr_zd_wheel_config_valid(const oamr_zd_wheel_config_t *config);

oamr_status_t oamr_zd_wheel_init(oamr_zd_wheel_t *wheel, const oamr_zd_wheel_config_t *config);

/* Live tuning (/debug/tune). The whole set is validated first; INVALID leaves
 * the previous tuning unchanged. */
oamr_status_t oamr_zd_wheel_set_tuning(oamr_zd_wheel_t *wheel, const oamr_zd_tuning_t *tuning);

/* Ripple table (/debug/enc_cal): every entry finite and inside
 * [OAMR_ZD_CAL_MIN, OAMR_ZD_CAL_MAX], or nothing changes (INVALID). */
oamr_status_t oamr_zd_wheel_load_cal(oamr_zd_wheel_t *wheel, const float *table, uint32_t n);
void oamr_zd_wheel_clear_cal(oamr_zd_wheel_t *wheel);

/* Measured wheel speed from the accumulated position at now_us: estimator,
 * then the no-edge rule, then the ripple table at the current angle. */
float oamr_zd_wheel_measure(oamr_zd_wheel_t *wheel, int32_t position, uint64_t no_edge_us,
                            uint64_t now_us);

/* One control step at the legacy 50 Hz cadence (the integral is per tick, as
 * in the legacy PID, so the legacy gains keep their meaning). Returns the
 * signed PWM value, clamped to [-pwm_max, pwm_max]. A zero target, or a
 * non-finite or out-of-range target, gives 0 PWM and resets the PID
 * (legacy fullStop: coast, PID reset). */
float oamr_zd_wheel_step(oamr_zd_wheel_t *wheel, float target_rpm, float measured_rpm);

/* Clear the PID state (legacy PID::reset). */
void oamr_zd_wheel_reset(oamr_zd_wheel_t *wheel);

/* Building blocks, exposed for the host tests. */
void oamr_zd_vel_est_reset(oamr_zd_vel_est_t *est);
float oamr_zd_vel_est_update(oamr_zd_vel_est_t *est, int32_t count, uint64_t now_us,
                             float counts_per_rev, uint32_t window_counts, uint64_t max_age_us);
void oamr_zd_pid_init(oamr_zd_pid_t *pid, float min_val, float max_val, float kp, float ki,
                      float kd);
float oamr_zd_pid_compute(oamr_zd_pid_t *pid, float setpoint, float measured);
void oamr_zd_pid_reset(oamr_zd_pid_t *pid);
float oamr_zd_feedforward(const oamr_zd_tuning_t *tuning, float target_rpm);
float oamr_zd_cal_apply(const oamr_zd_cal_t *cal, float rpm, int32_t position,
                        float counts_per_rev);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_WHEEL_CTRL_H */

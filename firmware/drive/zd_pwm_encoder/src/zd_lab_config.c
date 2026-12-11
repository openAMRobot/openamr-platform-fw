/* SPDX-License-Identifier: MIT */
#include "oamr/zd_lab_config.h"

#include <string.h>

void oamr_zd_lab_backend_config(oamr_zd_backend_config_t *c)
{
    uint8_t w;
    if (c == NULL) {
        return;
    }
    /* TIM3 is a 16-bit timer, TIM23 a 32-bit one (RM0468). */
    c->quad[OAMR_ZD_WHEEL_LEFT].counter_bits = 16u;
    c->quad[OAMR_ZD_WHEEL_LEFT].invert = OAMR_ZD_LAB_LEFT_ENC_INVERT;
    c->quad[OAMR_ZD_WHEEL_RIGHT].counter_bits = 32u;
    c->quad[OAMR_ZD_WHEEL_RIGHT].invert = OAMR_ZD_LAB_RIGHT_ENC_INVERT;
#if defined(OAMR_ZD_BOARD_TEENSY)
    /* PJRC Encoder returns a full signed 32-bit position and already handles
     * the configured A/B mounting inversion. */
    c->quad[OAMR_ZD_WHEEL_LEFT].counter_bits = 32u;
    c->quad[OAMR_ZD_WHEEL_LEFT].invert = false;
    c->quad[OAMR_ZD_WHEEL_RIGHT].invert = false;
#endif
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        oamr_zd_wheel_config_t *wc = &c->wheel[w];
        c->quad[w].max_delta_counts = OAMR_ZD_LAB_MAX_DELTA_COUNTS;
        (void)memset(wc, 0, sizeof(*wc));
        wc->counts_per_rev = OAMR_ZD_LAB_COUNTS_PER_REV;
        wc->vel_window_counts = OAMR_ZD_LAB_VEL_WINDOW_COUNTS;
        wc->vel_max_age_us = OAMR_ZD_LAB_VEL_MAX_AGE_US;
        wc->no_edge_stop_us = OAMR_ZD_LAB_NO_EDGE_STOP_US;
        wc->max_target_rpm = OAMR_ZD_LAB_MAX_WHEEL_RPM;
        wc->tuning.kp = OAMR_ZD_LAB_KP;
        wc->tuning.ki = OAMR_ZD_LAB_KI;
        wc->tuning.kd = OAMR_ZD_LAB_KD;
        wc->tuning.kff = OAMR_ZD_LAB_KFF;
        wc->tuning.ff_offset = OAMR_ZD_LAB_FF_OFFSET;
        wc->tuning.dither_amp = OAMR_ZD_LAB_DITHER_AMP;
        wc->tuning.dither_below_rpm = OAMR_ZD_LAB_DITHER_BELOW_RPM;
        wc->tuning.pwm_max = OAMR_ZD_LAB_PWM_MAX;
        wc->tuning.output_gain = 1.0f;
    }
    c->wheel[OAMR_ZD_WHEEL_RIGHT].tuning.output_gain = OAMR_ZD_LAB_RIGHT_GAIN;
    c->motor_invert[OAMR_ZD_WHEEL_LEFT] = OAMR_ZD_LAB_LEFT_MOTOR_INVERT;
    c->motor_invert[OAMR_ZD_WHEEL_RIGHT] = OAMR_ZD_LAB_RIGHT_MOTOR_INVERT;
    c->gear_ratio = OAMR_ZD_LAB_GEAR_RATIO;
    c->control_period_us = OAMR_ZD_LAB_CONTROL_PERIOD_US;
    c->encoder_suspect_window_us = OAMR_ZD_DEV_ENCODER_SUSPECT_WINDOW_US;
    c->command_timeout_us = OAMR_ZD_LAB_COMMAND_TIMEOUT_US;
}

void oamr_zd_lab_drive_config(oamr_drive_control_config_t *c)
{
    if (c == NULL) {
        return;
    }
    (void)memset(c, 0, sizeof(*c));
    c->configured_profile = OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER;
    c->geometry.wheel_radius_m = OAMR_ZD_LAB_WHEEL_DIAMETER_M * 0.5f;
    c->geometry.track_m = OAMR_ZD_LAB_TRACK_M;
    /* Same proposed limits as the Option A image (app_drive.c); the rim
     * ceiling stays at the common 0.5 m/s, below the legacy 68 rpm
     * (0.71 m/s at 0.2 m). TODO(Evans): confirm for the lab robot. */
    c->limits.max_linear_mps = OAMR_LINEAR_CEILING_MPS;
    c->limits.max_angular_rps = 1.0f;
    c->limits.max_wheel_rim_mps = OAMR_LINEAR_CEILING_MPS;
    c->limits.linear_accel_mps2 = 0.5f;
    c->limits.linear_decel_mps2 = 1.5f;
    c->limits.angular_accel_rps2 = 2.0f;
    c->limits.angular_decel_rps2 = 3.0f;
    c->odometry.geometry = c->geometry;
    c->odometry.counts_per_rev = OAMR_ZD_LAB_COUNTS_PER_REV;
    c->odometry.max_delta_counts = OAMR_ZD_LAB_MAX_DELTA_COUNTS;
}

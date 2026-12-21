/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZD_LAB_CONFIG_H
#define OAMR_ZD_LAB_CONFIG_H

/*
 * Option B lab robot configuration. Every value is a starting reference for
 * the firmware owner to confirm on the lab robot; none is measured on the
 * H723. Sources:
 *   [T] the deployed Teensy overlay of this repository
 *       (boards/teensy_4_0/linorobot2_overlay/config/lino_base_config.h and
 *       src/firmware.ino);
 *   [R] the firmware owner's Option B requirements (track, encoder mode,
 *       gearhead, candidate pins).
 * The F446RE geometry, CPR and PID values of the krinkin port are not used.
 */

#include "oamr/drive_control.h"
#include "oamr/zd_pwm_encoder_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- geometry ---- */
#define OAMR_ZD_LAB_TRACK_M 0.46f          /* [T][R] physical lab track; not the 0.411 m sim value */
#define OAMR_ZD_LAB_WHEEL_DIAMETER_M 0.2f  /* [T] TODO(Evans): confirm on the lab robot */
#define OAMR_ZD_LAB_GEAR_RATIO 25.0f       /* [R] 4GN 25K nominal; TODO(Evans): delivered ratio */
/* ---- encoders (AS5040, 3.3 V A/B mode) ---- */
#define OAMR_ZD_LAB_COUNTS_PER_REV 1024.0f /* [T][R] legacy convention; TODO(Evans): confirm */
#define OAMR_ZD_LAB_LEFT_ENC_INVERT true   /* [T] MOTOR1_ENCODER_INV; TODO(Evans): bench */
#define OAMR_ZD_LAB_RIGHT_ENC_INVERT false /* [T] MOTOR2_ENCODER_INV; TODO(Evans): bench */
#define OAMR_ZD_LAB_MAX_DELTA_COUNTS 512u  /* half a wheel rev per 20 ms tick, about 9x the
                                              68 rpm legacy ceiling: above is a count jump */
#define OAMR_ZD_LAB_NO_EDGE_STOP_US 150000u /* [T] encoder.h: 150 ms without edge = stopped */
#define OAMR_ZD_LAB_VEL_WINDOW_COUNTS 12u  /* [T] VEL_WIN_COUNTS */
#define OAMR_ZD_LAB_VEL_MAX_AGE_US 200000u /* [T] VEL_MAX_AGE_US */
/* ---- motor outputs ---- */
#define OAMR_ZD_LAB_LEFT_MOTOR_INVERT false /* [T] MOTOR1_INV; TODO(Evans): bench */
#define OAMR_ZD_LAB_RIGHT_MOTOR_INVERT true /* [T] MOTOR2_INV; TODO(Evans): bench */
#define OAMR_ZD_LAB_PWM_HZ 3000u           /* [T][R] legacy 3 kHz baseline */
#define OAMR_ZD_LAB_PWM_MAX 1023.0f        /* [T] PWM_BITS 10 */
#define OAMR_ZD_LAB_MOTOR_MAX_RPM 80.0f    /* [T] MOTOR_MAX_RPM (wheel rpm) */
#define OAMR_ZD_LAB_MAX_RPM_RATIO 0.85f    /* [T] MAX_RPM_RATIO -> 68 rpm */
/* ---- tuning (starting references, [T]) ---- */
#define OAMR_ZD_LAB_KP 2.0f
#define OAMR_ZD_LAB_KI 0.1f
#define OAMR_ZD_LAB_KD 0.1f
#define OAMR_ZD_LAB_KFF 7.87f
#define OAMR_ZD_LAB_FF_OFFSET 21.0f
#define OAMR_ZD_LAB_DITHER_AMP 92.0f
#define OAMR_ZD_LAB_DITHER_BELOW_RPM 13.0f
#define OAMR_ZD_LAB_RIGHT_GAIN 1.0f        /* [T] MOTOR2_GAIN */
/* ---- timing ---- */
#define OAMR_ZD_LAB_CONTROL_PERIOD_US 20000u  /* 50 Hz */
/* CMD-VEL-TIMEOUT (decisions register, openAMRobot/.github#128, 20 Dec 2026):
 * /cmd_vel is stale 200 ms after the last accepted command, as on the H723.
 * A build may shorten it, never lengthen it. Was 500 ms until fix3.2. */
#define OAMR_ZD_LAB_COMMAND_TIMEOUT_US 200000u
/* Development parameter, NOT tuned: output driven with no encoder edge for
 * this long latches ENCODER_SUSPECT. Chosen only to exceed the legacy
 * 150 ms no-edge stop and the 200 ms command baseline so a start from rest
 * is not flagged in SIL. TODO(Evans): set from the measured breakaway time
 * of the lab wheels at the lowest commanded duty. */
#define OAMR_ZD_DEV_ENCODER_SUSPECT_WINDOW_US 500000u

/* Wheel limits derived from the legacy ceiling, for the drive core. */
#define OAMR_ZD_LAB_MAX_WHEEL_RPM (OAMR_ZD_LAB_MOTOR_MAX_RPM * OAMR_ZD_LAB_MAX_RPM_RATIO)

/* Fills the backend config with the values above. read_counter, counter_ctx,
 * output and pwm_period are the caller's (board or test). */
void oamr_zd_lab_backend_config(oamr_zd_backend_config_t *config);

/* Fills the drive-core config (profile zd_pwm_encoder, 0.46 m track) from the
 * values above, with the Stage 1 bench motion limits set in zd_lab_config.c. */
void oamr_zd_lab_drive_config(oamr_drive_control_config_t *config);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_LAB_CONFIG_H */

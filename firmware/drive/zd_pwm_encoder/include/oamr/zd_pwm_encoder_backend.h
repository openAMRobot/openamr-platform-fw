/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZD_PWM_ENCODER_BACKEND_H
#define OAMR_ZD_PWM_ENCODER_BACKEND_H

/*
 * Option B slot (ZD motors, PWM and direction, AS5040 encoders). On hold
 * until Evans writes its specification. Every call returns
 * OAMR_STATUS_ERROR and the state carries OAMR_DRIVE_INHIBIT_NOT_IMPLEMENTED.
 * A board build with this profile stops at configure time.
 */

#include "oamr/drive_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t calls; /* every call is counted, none does anything */
} oamr_zd_pwm_encoder_backend_t;

extern const oamr_drive_backend_ops_t oamr_zd_pwm_encoder_ops;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_PWM_ENCODER_BACKEND_H */

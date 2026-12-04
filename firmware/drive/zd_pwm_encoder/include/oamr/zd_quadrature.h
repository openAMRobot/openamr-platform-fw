/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Quadrature counter accumulation for one AS5040 A/B channel read through a
 * timer in encoder mode (x4 counting).
 *
 * Derived from firmware_stm32/Inc/encoder_math.h of linorobot2_hardware_stm32
 * (github.com/krinkin/linorobot2_hardware_stm32, branch stm32, commit
 * 3123b90846c1f7c8bde5f30d67cffe7ac99c084b), Apache License 2.0, copyright
 * its contributors. Modified by OpenAMRobot (2026): ported from C++ to C11,
 * velocity moved to oamr/zd_wheel_ctrl.h, added count-jump rejection, the
 * no-edge interval and a wrapping 32-bit position. See THIRD_PARTY_NOTICES.md.
 *
 * Portable: no HAL, no registers. The board reads the timer counter and passes
 * the raw value here.
 */
#ifndef OAMR_ZD_QUADRATURE_H
#define OAMR_ZD_QUADRATURE_H

#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t counter_bits;       /* 16 (TIM3) or 32 (TIM23) */
    bool invert;                /* mounting sign: true makes robot-forward positive */
    uint32_t max_delta_counts;  /* |delta| above this in one sample is a jump; > 0 and
                                   below half the counter range */
} oamr_zd_quad_config_t;

typedef enum {
    OAMR_ZD_QUAD_SEEDED = 0, /* first sample: reference taken, no delta */
    OAMR_ZD_QUAD_DELTA,      /* delta accepted (may be 0) */
    OAMR_ZD_QUAD_JUMP,       /* |delta| > max_delta_counts: dropped, reseeded */
    OAMR_ZD_QUAD_INVALID     /* not configured or bad argument */
} oamr_zd_quad_result_t;

typedef struct {
    oamr_zd_quad_config_t cfg;
    bool configured;
    bool seeded;
    uint32_t last_raw;
    int32_t position;        /* robot-forward positive, wraps modulo 2^32 */
    int32_t last_delta;
    uint64_t last_edge_us;   /* time of the last sample with a non-zero delta */
    uint64_t last_sample_us;
    uint32_t samples;
    uint32_t jumps;
    uint32_t wraps;          /* raw counter crossed its top or bottom */
    uint32_t width_violations; /* raw value beyond counter_bits (masked): wrap anomaly */
} oamr_zd_quad_t;

bool oamr_zd_quad_config_valid(const oamr_zd_quad_config_t *config);

/* INVALID for a bad config (the channel then rejects every sample). */
oamr_status_t oamr_zd_quad_init(oamr_zd_quad_t *quad, const oamr_zd_quad_config_t *config);

/* Feed the raw timer counter sampled at now_us. A timer of counter_bits wraps
 * modulo 2^bits; a delta is taken modulo that range, so wrap is exact as long
 * as fewer than 2^(bits-1) counts pass between two samples. */
oamr_zd_quad_result_t oamr_zd_quad_update(oamr_zd_quad_t *quad, uint32_t raw, uint64_t now_us);

/* Time since the last edge; UINT64_MAX if no edge was ever seen. */
uint64_t oamr_zd_quad_no_edge_us(const oamr_zd_quad_t *quad, uint64_t now_us);

/* Forget the reference; the next sample seeds again. Position is kept. */
void oamr_zd_quad_reseed(oamr_zd_quad_t *quad);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_QUADRATURE_H */

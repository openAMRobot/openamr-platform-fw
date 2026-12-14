/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Derived from firmware_stm32/Inc/encoder_math.h of linorobot2_hardware_stm32
 * (krinkin/linorobot2_hardware_stm32, branch stm32, commit 3123b90), Apache
 * License 2.0, copyright its contributors. Modified by OpenAMRobot (2026); see
 * oamr/zd_quadrature.h and THIRD_PARTY_NOTICES.md.
 */
#include "oamr/zd_quadrature.h"

#include <stddef.h>
#include <string.h>

bool oamr_zd_quad_config_valid(const oamr_zd_quad_config_t *config)
{
    uint32_t half;
    if (config == NULL || (config->counter_bits != 16u && config->counter_bits != 32u)) {
        return false;
    }
    half = (config->counter_bits == 16u) ? 0x8000u : 0x80000000u;
    return config->max_delta_counts > 0u && config->max_delta_counts < half;
}

oamr_status_t oamr_zd_quad_init(oamr_zd_quad_t *quad, const oamr_zd_quad_config_t *config)
{
    if (quad == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(quad, 0, sizeof(*quad));
    quad->last_edge_us = UINT64_MAX;
    if (!oamr_zd_quad_config_valid(config)) {
        return OAMR_STATUS_INVALID;
    }
    quad->cfg = *config;
    quad->configured = true;
    return OAMR_STATUS_OK;
}

/* Signed modular difference of two counter values of the given width. */
static int32_t counter_delta(uint32_t now, uint32_t before, uint8_t bits)
{
    if (bits == 16u) {
        uint16_t d = (uint16_t)((uint16_t)now - (uint16_t)before);
        return (d < 0x8000u) ? (int32_t)d : (int32_t)d - 0x10000;
    } else {
        uint32_t d = now - before;
        return (d <= (uint32_t)INT32_MAX) ? (int32_t)d : -(int32_t)(~d) - 1;
    }
}

static uint32_t magnitude(int32_t v)
{
    return (v < 0) ? (uint32_t)(-(v + 1)) + 1u : (uint32_t)v;
}

oamr_zd_quad_result_t oamr_zd_quad_update(oamr_zd_quad_t *quad, uint32_t raw, uint64_t now_us)
{
    int32_t delta;
    uint32_t mask;

    if (quad == NULL || !quad->configured) {
        return OAMR_ZD_QUAD_INVALID;
    }
    mask = (quad->cfg.counter_bits == 16u) ? 0xFFFFu : 0xFFFFFFFFu;
    if ((raw & ~mask) != 0u) {
        quad->width_violations += 1u;
    }
    raw &= mask;
    quad->samples += 1u;
    quad->last_sample_us = now_us;
    if (!quad->seeded) {
        /* A stale power-on counter never produces a delta. */
        quad->seeded = true;
        quad->last_raw = raw;
        quad->last_delta = 0;
        return OAMR_ZD_QUAD_SEEDED;
    }
    delta = counter_delta(raw, quad->last_raw, quad->cfg.counter_bits);
    if (magnitude(delta) > quad->cfg.max_delta_counts) {
        quad->jumps += 1u;
        quad->last_raw = raw;
        quad->last_delta = 0;
        return OAMR_ZD_QUAD_JUMP;
    }
    if ((delta > 0 && raw < quad->last_raw) || (delta < 0 && raw > quad->last_raw)) {
        quad->wraps += 1u;
    }
    quad->last_raw = raw;
    if (quad->cfg.invert) {
        delta = -delta; /* |delta| < 2^31, no overflow */
    }
    quad->last_delta = delta;
    quad->position = (int32_t)((uint32_t)quad->position + (uint32_t)delta);
    if (delta != 0) {
        quad->last_edge_us = now_us;
    }
    return OAMR_ZD_QUAD_DELTA;
}

uint64_t oamr_zd_quad_no_edge_us(const oamr_zd_quad_t *quad, uint64_t now_us)
{
    if (quad == NULL || quad->last_edge_us == UINT64_MAX || now_us < quad->last_edge_us) {
        return UINT64_MAX;
    }
    return now_us - quad->last_edge_us;
}

void oamr_zd_quad_reseed(oamr_zd_quad_t *quad)
{
    if (quad != NULL) {
        quad->seeded = false;
    }
}

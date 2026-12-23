/* SPDX-License-Identifier: MIT */
#include "oamr/iwdg_timing.h"

#include <stddef.h>

static const uint32_t legal_div[] = {4u, 8u, 16u, 32u, 64u, 128u, 256u};

uint32_t oamr_iwdg_pr_code(uint32_t div)
{
    uint32_t i;

    for (i = 0u; i < (uint32_t)(sizeof(legal_div) / sizeof(legal_div[0])); i++) {
        if (legal_div[i] == div) {
            return i;
        }
    }
    return UINT32_MAX;
}

uint32_t oamr_iwdg_pick_div(uint32_t reach_ms, uint32_t lsi_nominal_hz)
{
    uint32_t i;

    if (reach_ms == 0u || lsi_nominal_hz == 0u) {
        return 0u;
    }
    for (i = 0u; i < (uint32_t)(sizeof(legal_div) / sizeof(legal_div[0])); i++) {
        uint64_t reach = ((uint64_t)OAMR_IWDG_COUNTS_MAX * legal_div[i] * 1000u) / lsi_nominal_hz;

        if (reach >= reach_ms) {
            return legal_div[i];
        }
    }
    return 0u;
}

oamr_status_t oamr_iwdg_reload_for(uint32_t timeout_ms, uint32_t div, uint32_t lsi_nominal_hz,
                                   uint32_t *reload)
{
    uint64_t counts;
    uint64_t denom;

    if (reload == NULL || timeout_ms == 0u || lsi_nominal_hz == 0u || oamr_iwdg_pr_code(div) == UINT32_MAX) {
        return OAMR_STATUS_INVALID;
    }
    denom = (uint64_t)div * 1000u;
    counts = ((uint64_t)timeout_ms * lsi_nominal_hz + denom / 2u) / denom;
    if (counts < 1u || counts > OAMR_IWDG_COUNTS_MAX) {
        return OAMR_STATUS_INVALID;
    }
    *reload = (uint32_t)(counts - 1u);
    return OAMR_STATUS_OK;
}

uint32_t oamr_iwdg_timeout_us(uint32_t div, uint32_t reload, uint32_t lsi_hz)
{
    uint64_t us;

    if (lsi_hz == 0u || reload >= OAMR_IWDG_COUNTS_MAX || oamr_iwdg_pr_code(div) == UINT32_MAX) {
        return 0u;
    }
    us = ((uint64_t)div * ((uint64_t)reload + 1u) * 1000000u) / lsi_hz;
    return us > UINT32_MAX ? UINT32_MAX : (uint32_t)us;
}

/* SPDX-License-Identifier: MIT */
#include "oamr/debounce.h"

#include <stddef.h>

oamr_status_t oamr_debounce_init(oamr_debounce_t *d, uint32_t stable_us, uint32_t max_gap_us)
{
    if (d == NULL) {
        return OAMR_STATUS_INVALID;
    }
    d->valid = false;
    d->state = OAMR_DEBOUNCE_UNKNOWN;
    d->have_sample = false;
    d->candidate_high = false;
    d->candidate_since_us = 0u;
    d->last_sample_us = 0u;
    d->transitions = 0u;
    d->glitches = 0u;
    d->gaps = 0u;
    d->stable_us = 0u;
    d->max_gap_us = 0u;
    if (stable_us == 0u || max_gap_us <= stable_us) {
        return OAMR_STATUS_INVALID;
    }
    d->stable_us = stable_us;
    d->max_gap_us = max_gap_us;
    d->valid = true;
    return OAMR_STATUS_OK;
}

void oamr_debounce_reset(oamr_debounce_t *d)
{
    if (d == NULL) {
        return;
    }
    d->state = OAMR_DEBOUNCE_UNKNOWN;
    d->have_sample = false;
}

static bool debounce_pending(const oamr_debounce_t *d)
{
    /* A candidate is pending while it differs from the accepted state. */
    if (d->state == OAMR_DEBOUNCE_UNKNOWN) {
        return true;
    }
    return d->candidate_high != (d->state == OAMR_DEBOUNCE_HIGH);
}

oamr_status_t oamr_debounce_update(oamr_debounce_t *d, bool level_high, uint64_t now_us, bool *changed)
{
    oamr_debounce_state_t wanted;

    if (changed != NULL) {
        *changed = false;
    }
    if (d == NULL || !d->valid) {
        return OAMR_STATUS_INVALID;
    }
    if (d->have_sample && now_us < d->last_sample_us) {
        oamr_debounce_reset(d);
        return OAMR_STATUS_INVALID;
    }
    if (d->have_sample && (now_us - d->last_sample_us) > (uint64_t)d->max_gap_us) {
        if (d->state != OAMR_DEBOUNCE_UNKNOWN) {
            d->state = OAMR_DEBOUNCE_UNKNOWN;
            d->transitions++;
            if (changed != NULL) {
                *changed = true;
            }
        }
        d->gaps++;
        d->have_sample = false;
    }
    if (!d->have_sample) {
        d->have_sample = true;
        d->candidate_high = level_high;
        d->candidate_since_us = now_us;
    } else if (level_high != d->candidate_high) {
        if (debounce_pending(d)) {
            d->glitches++;
        }
        d->candidate_high = level_high;
        d->candidate_since_us = now_us;
    }
    d->last_sample_us = now_us;

    wanted = d->candidate_high ? OAMR_DEBOUNCE_HIGH : OAMR_DEBOUNCE_LOW;
    if (wanted != d->state && (now_us - d->candidate_since_us) >= (uint64_t)d->stable_us) {
        d->state = wanted;
        d->transitions++;
        if (changed != NULL) {
            *changed = true;
        }
    }
    return OAMR_STATUS_OK;
}

oamr_debounce_state_t oamr_debounce_state(const oamr_debounce_t *d)
{
    if (d == NULL || !d->valid) {
        return OAMR_DEBOUNCE_UNKNOWN;
    }
    return d->state;
}

/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DEBOUNCE_H
#define OAMR_DEBOUNCE_H

#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Debouncer for one digital input, driven by the main loop with a boot-relative
 * microsecond time (the board's monotonic clock). It reads levels: what a
 * level means is applied afterwards by the caller.
 *
 * A level is accepted only when it has been seen on every sample for at least
 * stable_us. Until the first level has been stable once, the state is UNKNOWN;
 * an input that is UNKNOWN must be treated as the safe side by the caller (the
 * PNOZ s3 Y32 diagnostic input, for example, as "stop": low or unknown is stop).
 *
 * Sampling gap: if two samples are more than max_gap_us apart the main loop
 * was not watching, so the time between them cannot count as stable time. The
 * state returns to UNKNOWN and timing restarts at the new sample.
 *
 * Limits: a sampled debouncer cannot see a pulse that starts and ends between
 * two samples; the EXTI edge counters of the board layer cover that.
 */
typedef enum {
    OAMR_DEBOUNCE_UNKNOWN = 0,
    OAMR_DEBOUNCE_LOW = 1,
    OAMR_DEBOUNCE_HIGH = 2
} oamr_debounce_state_t;

typedef struct {
    uint32_t stable_us;
    uint32_t max_gap_us;
    oamr_debounce_state_t state;
    bool have_sample;
    bool candidate_high;
    uint64_t candidate_since_us;
    uint64_t last_sample_us;
    uint32_t transitions; /* accepted changes, including UNKNOWN -> level */
    uint32_t glitches;    /* pending changes dropped before they were stable */
    uint32_t gaps;        /* sampling gaps that sent the state back to UNKNOWN */
    bool valid;
} oamr_debounce_t;

/* stable_us >= 1 and max_gap_us > stable_us, else OAMR_STATUS_INVALID. */
oamr_status_t oamr_debounce_init(oamr_debounce_t *d, uint32_t stable_us, uint32_t max_gap_us);

/* Back to UNKNOWN, forgetting the candidate (after a clock discontinuity). */
void oamr_debounce_reset(oamr_debounce_t *d);

/*
 * Feeds one sample. *changed (if not NULL) is set to whether the state changed
 * in this call. Returns OAMR_STATUS_OK, or OAMR_STATUS_INVALID if the object is
 * not initialised or now_us is earlier than the previous sample (the state is
 * then reset to UNKNOWN: a clock that goes backwards proves nothing).
 */
oamr_status_t oamr_debounce_update(oamr_debounce_t *d, bool level_high, uint64_t now_us, bool *changed);

oamr_debounce_state_t oamr_debounce_state(const oamr_debounce_t *d);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DEBOUNCE_H */

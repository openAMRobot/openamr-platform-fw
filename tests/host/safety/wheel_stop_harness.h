/* SPDX-License-Identifier: MIT */
#ifndef OAMR_TEST_WHEEL_STOP_HARNESS_H
#define OAMR_TEST_WHEEL_STOP_HARNESS_H
/*
 * TEST HARNESS ONLY, NOT FIRMWARE. The wheel stop qualification of the model of platform-fw #84 (tools/spec/model.py, BasePermitModel):
 * wheel samples with their session and sequence, the v / w and per-wheel criteria, the freshness and the hold time. The firmware has none of
 * this: it has ONE base_stopped rule (firmware/base_status, board_base_stopped()), and the permit producer takes its result as a stop
 * evidence (oamr_base_permit_base_stop). The vectors of #84 are expressed in wheel samples, so the vector driver and the unit tests of the
 * permit use this harness to turn them into the evidence, which keeps the vectors unchanged and the criterion out of the firmware.
 * Header only (static inline), so that a plain compiler command line can build the vector driver.
 */
#include "oamr/base_permit.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    float stop_v_max;        /* |(vl + vr) / 2| below this; 0 = criterion off */
    float stop_w_max;        /* |(vr - vl) / track| below this; 0 = off */
    float stop_wheel_max;    /* |v| of each wheel below this; 0 = off */
    uint32_t stop_hold_us;   /* the criteria must hold continuously this long */
    uint32_t wheel_stale_us; /* a wheel sample older than this is not evidence */
    float track_m;
} wheel_stop_cfg_t;

typedef struct {
    uint32_t session;
    bool has_seq;
    uint32_t last_seq;
    bool has_sample;
    uint64_t rx_us;
    float v;
} wheel_src_t;

typedef struct {
    wheel_stop_cfg_t cfg;
    wheel_src_t src[2];
    bool have_since;
    uint64_t since_us;
} wheel_stop_t;

static inline bool wheel_stop_configured(const wheel_stop_cfg_t *c)
{
    bool vw = c->stop_v_max > 0.0f && c->stop_w_max > 0.0f && c->track_m > 0.0f;
    bool wheel = c->stop_wheel_max > 0.0f;
    /* A criterion that is half configured is a configuration error, not "off". */
    bool vw_partial = (c->stop_v_max > 0.0f || c->stop_w_max > 0.0f || c->track_m > 0.0f) && !vw;

    return (vw || wheel) && !vw_partial && c->stop_hold_us > 0u;
}

static inline void wheel_stop_init(wheel_stop_t *w, const wheel_stop_cfg_t *cfg)
{
    memset(w, 0, sizeof(*w));
    if (cfg != NULL) {
        w->cfg = *cfg;
    }
}

static inline void wheel_stop_boot(wheel_stop_t *w)
{
    wheel_stop_cfg_t cfg = w->cfg;

    memset(w, 0, sizeof(*w));
    w->cfg = cfg;
}

static inline void wheel_stop_session(wheel_stop_t *w, unsigned side, uint32_t session)
{
    if (side < 2u) {
        memset(&w->src[side], 0, sizeof(w->src[side]));
        w->src[side].session = session;
    }
}

/* Returns -1 when the sample is accepted, else the oamr_reject_t. Any rejection drops the sample and restarts the qualification. */
static inline int wheel_stop_wheel(wheel_stop_t *w, unsigned side, uint32_t session, uint32_t seq, bool valid, float v, uint64_t now_us)
{
    wheel_src_t *s;
    int why = -1;

    if (side >= 2u) {
        return -1;
    }
    s = &w->src[side];
    if (s->session == 0u || session != s->session) {
        why = OAMR_REJ_WRONG_SESSION;
    } else if (!valid) {
        s->has_sample = false;
        why = OAMR_REJ_INVALID;
    } else if (s->has_seq && seq == s->last_seq) {
        why = OAMR_REJ_DUPLICATE;
    } else if (s->has_seq && seq < s->last_seq) {
        why = OAMR_REJ_OUT_OF_ORDER;
    }
    if (why >= 0) {
        s->has_sample = false;
        w->have_since = false;
        return why;
    }
    s->has_seq = true;
    s->last_seq = seq;
    s->has_sample = true;
    s->rx_us = now_us;
    s->v = v;
    return -1;
}

static inline bool wheel_stop_fresh(const wheel_src_t *s, uint64_t now_us, uint32_t stale_us)
{
    return s->has_sample && now_us >= s->rx_us && (now_us - s->rx_us) <= stale_us;
}

static inline bool wheel_stop_moving(const wheel_stop_t *w)
{
    const wheel_stop_cfg_t *c = &w->cfg;
    float vl = w->src[0].v;
    float vr = w->src[1].v;

    if (!isfinite(vl) || !isfinite(vr)) {
        return true;
    }
    if (c->stop_wheel_max > 0.0f && (fabsf(vl) >= c->stop_wheel_max || fabsf(vr) >= c->stop_wheel_max)) {
        return true;
    }
    if (c->stop_v_max > 0.0f) {
        float v = (vl + vr) / 2.0f;
        float wz = (vr - vl) / c->track_m;

        if (!isfinite(v) || !isfinite(wz) || fabsf(v) >= c->stop_v_max || fabsf(wz) >= c->stop_w_max) {
            return true;
        }
    }
    return false;
}

/* The stop evidence at now_us (once per tick, after the wheel samples of the tick). */
static inline oamr_base_stop_evidence_t wheel_stop_evidence(wheel_stop_t *w, uint64_t now_us)
{
    if (!wheel_stop_fresh(&w->src[0], now_us, w->cfg.wheel_stale_us) || !wheel_stop_fresh(&w->src[1], now_us, w->cfg.wheel_stale_us)) {
        w->have_since = false;
        return OAMR_STOP_EVIDENCE_UNKNOWN;
    }
    if (wheel_stop_moving(w)) {
        w->have_since = false;
        return OAMR_STOP_EVIDENCE_MOVING;
    }
    if (!w->have_since) {
        w->have_since = true;
        w->since_us = now_us;
    }
    return ((now_us - w->since_us) < w->cfg.stop_hold_us) ? OAMR_STOP_EVIDENCE_NOT_QUALIFIED : OAMR_STOP_EVIDENCE_STOPPED;
}

#endif /* OAMR_TEST_WHEEL_STOP_HARNESS_H */

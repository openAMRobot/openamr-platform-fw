/* SPDX-License-Identifier: MIT */
#include "oamr/zd_output.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

oamr_zd_wheel_out_t oamr_zd_output_plan(float pwm, float pwm_max, uint32_t period, bool invert)
{
    oamr_zd_wheel_out_t o = {OAMR_ZD_DIR_NONE, 0u};
    float mag;
    float c;

    if (!isfinite(pwm) || !isfinite(pwm_max) || pwm_max <= 0.0f || period == 0u) {
        return o;
    }
    if (invert) {
        pwm = -pwm;
    }
    mag = fabsf(pwm);
    if (mag > pwm_max) {
        mag = pwm_max;
    }
    c = (mag / pwm_max) * (float)period;
    o.compare = (c >= (float)period) ? period : (uint32_t)c;
    if (o.compare == 0u) {
        return o; /* zero duty: direction NONE */
    }
    o.dir = (pwm > 0.0f) ? OAMR_ZD_DIR_FWD : OAMR_ZD_DIR_REV;
    return o;
}

static void confirm_none(oamr_zd_output_t *out, uint8_t w)
{
    out->confirmed[w].dir = OAMR_ZD_DIR_NONE;
    out->confirmed[w].compare = 0u;
    out->confirmed_valid[w] = true;
}

static bool both_confirmed_none(const oamr_zd_output_t *out)
{
    uint8_t w;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        if (!out->confirmed_valid[w] || out->confirmed[w].dir != OAMR_ZD_DIR_NONE ||
            out->confirmed[w].compare != 0u) {
            return false;
        }
    }
    return true;
}

/* Every output inactive through the adapter. Records what was confirmed;
 * does not change the latch state. */
static bool command_disable(oamr_zd_output_t *out, uint64_t now_us)
{
    uint8_t w;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        out->requested[w].dir = OAMR_ZD_DIR_NONE;
        out->requested[w].compare = 0u;
    }
    if (!out->ops.disable_all(out->ops.ctx, now_us)) {
        out->adapter_failures += 1u;
        for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
            out->confirmed_valid[w] = false;
        }
        return false;
    }
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        confirm_none(out, w);
    }
    return true;
}

static void latch_uncertain(oamr_zd_output_t *out)
{
    out->enabled = false;
    if (out->state == OAMR_ZD_OUT_READY) {
        out->state = OAMR_ZD_OUT_UNCERTAIN;
        out->latches += 1u;
    }
}

oamr_status_t oamr_zd_output_init(oamr_zd_output_t *out, const oamr_zd_output_ops_t *ops,
                                  uint32_t period, float pwm_max, bool left_invert,
                                  bool right_invert, uint64_t now_us)
{
    if (out == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(out, 0, sizeof(*out));
    out->state = OAMR_ZD_OUT_NOT_READY;
    if (ops == NULL || ops->apply == NULL || ops->disable_all == NULL || period == 0u ||
        !isfinite(pwm_max) || pwm_max <= 0.0f) {
        return OAMR_STATUS_INVALID;
    }
    out->ops = *ops;
    out->period = period;
    out->pwm_max = pwm_max;
    out->motor_invert[OAMR_ZD_WHEEL_LEFT] = left_invert;
    out->motor_invert[OAMR_ZD_WHEEL_RIGHT] = right_invert;
    out->enabled = false;
    oamr_zd_output_note(out, OAMR_ZD_EVT_BOOT, 0u, now_us);
    if (!command_disable(out, now_us)) {
        /* The pins were never confirmed inactive: stay NOT_READY. */
        return OAMR_STATUS_ERROR;
    }
    out->state = OAMR_ZD_OUT_READY;
    return OAMR_STATUS_OK;
}

void oamr_zd_output_disable_all(oamr_zd_output_t *out, uint64_t now_us)
{
    if (out == NULL || out->ops.disable_all == NULL) {
        return;
    }
    if (!command_disable(out, now_us)) {
        latch_uncertain(out);
    }
}

void oamr_zd_output_enable(oamr_zd_output_t *out, bool enabled, uint64_t now_us)
{
    if (out == NULL) {
        return;
    }
    if (!enabled) {
        oamr_zd_output_disable_all(out, now_us);
        out->enabled = false;
        return;
    }
    /* Only a READY output (every pin state confirmed) can be enabled. */
    out->enabled = (out->state == OAMR_ZD_OUT_READY);
}

oamr_status_t oamr_zd_output_rearm(oamr_zd_output_t *out, uint64_t now_us)
{
    if (out == NULL || out->ops.apply == NULL || out->ops.disable_all == NULL) {
        return OAMR_STATUS_INVALID;
    }
    out->enabled = false;
    if (out->state == OAMR_ZD_OUT_READY) {
        return OAMR_STATUS_OK;
    }
    /* Always a fresh disable: an old confirmation does not prove the pins
     * are still inactive. */
    if (!command_disable(out, now_us) || !both_confirmed_none(out)) {
        return OAMR_STATUS_ERROR;
    }
    out->state = OAMR_ZD_OUT_READY;
    out->rearms += 1u;
    return OAMR_STATUS_OK;
}

bool oamr_zd_output_ready(const oamr_zd_output_t *out)
{
    return out != NULL && out->state == OAMR_ZD_OUT_READY;
}

oamr_status_t oamr_zd_output_set(oamr_zd_output_t *out, uint8_t wheel, float pwm,
                                 uint64_t now_us)
{
    oamr_zd_wheel_out_t want;
    if (out == NULL || out->ops.apply == NULL || wheel >= OAMR_ZD_WHEELS) {
        return OAMR_STATUS_INVALID;
    }
    out->requests += 1u;
    if (out->state != OAMR_ZD_OUT_READY) {
        /* Latched: the request is refused. The wheel is driven to NONE to
         * collect a confirmed disable; this never clears the latch. */
        out->refused += 1u;
        out->enabled = false;
        out->requested[wheel].dir = OAMR_ZD_DIR_NONE;
        out->requested[wheel].compare = 0u;
        if (out->ops.apply(out->ops.ctx, wheel, OAMR_ZD_DIR_NONE, 0u, out->period, now_us)) {
            confirm_none(out, wheel);
        } else {
            out->adapter_failures += 1u;
            out->confirmed_valid[wheel] = false;
        }
        return OAMR_STATUS_ERROR;
    }
    want = oamr_zd_output_plan(out->enabled ? pwm : 0.0f, out->pwm_max, out->period,
                               out->motor_invert[wheel]);
    /* READY implies confirmed_valid on both wheels. Break before make
     * against what the adapter confirmed, never against a request. */
    if (want.dir != OAMR_ZD_DIR_NONE && out->confirmed[wheel].dir != OAMR_ZD_DIR_NONE &&
        want.dir != out->confirmed[wheel].dir) {
        /* One tick at NONE, zero duty. */
        want.dir = OAMR_ZD_DIR_NONE;
        want.compare = 0u;
        out->forced_neutral += 1u;
    }
    out->requested[wheel] = want;
    if (out->requests > OAMR_ZD_WHEELS && out->confirmed_valid[wheel] &&
        out->confirmed[wheel].dir == want.dir && out->confirmed[wheel].compare == want.compare) {
        return OAMR_STATUS_OK; /* unchanged confirmed state: no adapter rewrite */
    }
    if (!out->ops.apply(out->ops.ctx, wheel, want.dir, want.compare, out->period, now_us)) {
        out->adapter_failures += 1u;
        out->confirmed_valid[wheel] = false;
        latch_uncertain(out);
        /* Inhibit both wheels at once: the other wheel must not keep
         * driving while this one is unknown. */
        (void)command_disable(out, now_us);
        return OAMR_STATUS_ERROR;
    }
    out->confirmed[wheel] = want;
    out->confirmed_valid[wheel] = true;
    return OAMR_STATUS_OK;
}

void oamr_zd_output_note(oamr_zd_output_t *out, oamr_zd_event_t event, uint32_t detail,
                         uint64_t now_us)
{
    if (out != NULL && out->ops.note != NULL) {
        out->ops.note(out->ops.ctx, event, detail, now_us);
    }
}

/* ---- no-output adapter ---- */
static void log_put(oamr_zd_output_log_t *log, const oamr_zd_log_entry_t *e)
{
    log->ring[log->head] = *e;
    log->head = (log->head + 1u) % OAMR_ZD_LOG_DEPTH;
    log->total += 1u;
    if (e->event < 8u) {
        log->by_event[e->event] += 1u;
    }
    if (log->sink != NULL) {
        log->sink(log->sink_ctx, e);
    }
}

static bool log_apply(void *ctx, uint8_t wheel, oamr_zd_dir_t dir, uint32_t compare,
                      uint32_t period, uint64_t now_us)
{
    oamr_zd_output_log_t *log = (oamr_zd_output_log_t *)ctx;
    oamr_zd_log_entry_t e;
    if (log == NULL || wheel >= OAMR_ZD_WHEELS) {
        return false;
    }
    (void)memset(&e, 0, sizeof(e));
    e.at_us = now_us;
    e.event = (uint8_t)OAMR_ZD_EVT_APPLY;
    e.wheel = wheel;
    e.dir = (uint8_t)dir;
    e.compare = compare;
    e.period = period;
    if (dir != OAMR_ZD_DIR_NONE && dir != OAMR_ZD_DIR_FWD && dir != OAMR_ZD_DIR_REV) {
        log->both_dirs_seen += 1u;
    }
    log->state[wheel].dir = dir;
    log->state[wheel].compare = compare;
    log_put(log, &e);
    return true;
}

static bool log_disable(void *ctx, uint64_t now_us)
{
    oamr_zd_output_log_t *log = (oamr_zd_output_log_t *)ctx;
    oamr_zd_log_entry_t e;
    if (log == NULL) {
        return false;
    }
    (void)memset(&e, 0, sizeof(e));
    e.at_us = now_us;
    e.event = (uint8_t)OAMR_ZD_EVT_DISABLE;
    (void)memset(log->state, 0, sizeof(log->state));
    log_put(log, &e);
    return true;
}

static void log_note(void *ctx, oamr_zd_event_t event, uint32_t detail, uint64_t now_us)
{
    oamr_zd_output_log_t *log = (oamr_zd_output_log_t *)ctx;
    oamr_zd_log_entry_t e;
    if (log == NULL) {
        return;
    }
    (void)memset(&e, 0, sizeof(e));
    e.at_us = now_us;
    e.event = (uint8_t)event;
    e.compare = detail;
    log_put(log, &e);
}

const oamr_zd_output_ops_t oamr_zd_output_log_ops_template = {log_apply, log_disable, log_note,
                                                              NULL};

oamr_zd_output_ops_t oamr_zd_output_log_ops(oamr_zd_output_log_t *log)
{
    oamr_zd_output_ops_t ops = oamr_zd_output_log_ops_template;
    ops.ctx = log;
    return ops;
}

void oamr_zd_output_log_init(oamr_zd_output_log_t *log)
{
    if (log != NULL) {
        (void)memset(log, 0, sizeof(*log));
    }
}

bool oamr_zd_output_log_get(const oamr_zd_output_log_t *log, uint32_t n,
                            oamr_zd_log_entry_t *entry)
{
    uint32_t held;
    if (log == NULL || entry == NULL) {
        return false;
    }
    held = (log->total < OAMR_ZD_LOG_DEPTH) ? log->total : OAMR_ZD_LOG_DEPTH;
    if (n >= held) {
        return false;
    }
    *entry = log->ring[(log->head + OAMR_ZD_LOG_DEPTH - 1u - n) % OAMR_ZD_LOG_DEPTH];
    return true;
}

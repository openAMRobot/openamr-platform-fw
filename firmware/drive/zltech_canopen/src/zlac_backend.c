/* SPDX-License-Identifier: MIT */
#include "oamr/zlac_backend.h"

#include "oamr/co_cobid.h"
#include "oamr/co_nmt_emcy.h"
#include "oamr/zlac_telemetry.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ZLAC_NO_FIRST_BAD 0xFFu

const char *oamr_zlac_pin_result_name(oamr_zlac_pin_result_t result)
{
    switch (result) {
    case OAMR_ZLAC_PIN_RESULT_NONE:
        return "NONE";
    case OAMR_ZLAC_PIN_RESULT_MATCH:
        return "MATCH";
    case OAMR_ZLAC_PIN_RESULT_MISMATCH:
        return "MISMATCH";
    case OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH:
        return "SIZE_MISMATCH";
    case OAMR_ZLAC_PIN_RESULT_UNVERIFIED:
        return "UNVERIFIED";
    case OAMR_ZLAC_PIN_RESULT_PENDING:
        return "PENDING";
    default:
        return "unknown";
    }
}

const char *oamr_drive_readback_name(oamr_drive_readback_state_t state)
{
    switch (state) {
    case OAMR_DRIVE_READBACK_NOT_STARTED:
        return "NOT_STARTED";
    case OAMR_DRIVE_READBACK_RUNNING:
        return "RUNNING";
    case OAMR_DRIVE_READBACK_MATCH:
        return "MATCH";
    case OAMR_DRIVE_READBACK_MISMATCH:
        return "MISMATCH";
    case OAMR_DRIVE_READBACK_PENDING:
        return "PENDING";
    case OAMR_DRIVE_READBACK_UNVERIFIED:
        return "UNVERIFIED";
    default:
        return "unknown";
    }
}

static void push_fault(oamr_zlac_backend_t *b, oamr_drive_fault_kind_t kind, uint64_t at_us,
                       uint32_t detail)
{
    uint8_t slot;

    if (b->fault_count >= OAMR_ZLAC_FAULT_QUEUE) {
        b->fault_overflows += 1u;
        return;
    }
    slot = (uint8_t)((b->fault_head + b->fault_count) % OAMR_ZLAC_FAULT_QUEUE);
    b->faults[slot].kind = kind;
    b->faults[slot].at_us = at_us;
    b->faults[slot].detail = detail;
    b->fault_count = (uint8_t)(b->fault_count + 1u);
}

static bool zlac_send(void *ctx, const oamr_co_frame_t *frame)
{
    oamr_zlac_backend_t *b = (oamr_zlac_backend_t *)ctx;
    bool ok;

    if (b->bus_off) {
        b->tx_failures += 1u;
        return false;
    }
    ok = b->cfg.send(b->cfg.send_ctx, frame);
    if (ok) {
        b->frames_sent += 1u;
    } else {
        b->tx_failures += 1u;
    }
    return ok;
}

/* Every SDO request goes through here: only initiate-upload (40h) passes. */
static bool zlac_send_sdo(void *ctx, const oamr_co_frame_t *frame)
{
    oamr_zlac_backend_t *b = (oamr_zlac_backend_t *)ctx;

    if (frame == NULL || frame->dlc != 8u || frame->data[0] != 0x40u) {
        b->tx_failures += 1u;
        return false;
    }
    b->sdo_requests_sent += 1u;
    return zlac_send(ctx, frame);
}

static bool config_valid(const oamr_zlac_config_t *cfg)
{
    return cfg != NULL && oamr_co_node_id_valid(cfg->node_id) &&
           (cfg->left_sign == 1 || cfg->left_sign == -1) &&
           (cfg->right_sign == 1 || cfg->right_sign == -1) &&
           oamr_drive_units_valid(&cfg->units) && cfg->sdo_timeout_us > 0u &&
           (cfg->sdo_retries == 0u ||
            (cfg->sdo_late_guard_us > 0u && cfg->sdo_late_guard_us < cfg->sdo_timeout_us)) &&
           cfg->readback_max_age_us > 0u && cfg->heartbeat_timeout_us > 0u &&
           cfg->feedback_max_age_us > 0u && isfinite(cfg->max_feedback_rpm) &&
           cfg->max_feedback_rpm > 0.0f && cfg->send != NULL;
}

static void invalidate_feedback(oamr_zlac_backend_t *b)
{
    (void)memset(b->vel, 0, sizeof(b->vel));
    b->sw_valid = false;
    b->last_vel_us = 0u;
    b->last_pos_us = 0u;
    b->last_sw_us = 0u;
    b->counts.valid = false;
}

static oamr_status_t restart_readback(oamr_zlac_backend_t *b, uint64_t now_us)
{
    oamr_co_upl_config_t ucfg;

    (void)memset(&ucfg, 0, sizeof(ucfg));
    ucfg.node_id = b->cfg.node_id;
    ucfg.objects = b->objects;
    ucfg.n_objects = b->n_pins;
    ucfg.timeout_us = b->cfg.sdo_timeout_us;
    ucfg.max_retries = b->cfg.sdo_retries;
    ucfg.max_retries_set = true;
    ucfg.late_guard_us = b->cfg.sdo_late_guard_us;
    ucfg.send = zlac_send_sdo;
    ucfg.send_ctx = b;
    (void)now_us;
    (void)memset(b->pin_reports, 0, sizeof(b->pin_reports));
    b->first_bad = ZLAC_NO_FIRST_BAD;
    b->readback_reported = false;
    b->readback_restarts += 1u;
    if (oamr_co_upl_init(&b->sched, &ucfg) == OAMR_CO_UPL_NOT_CONFIGURED) {
        b->readback = OAMR_DRIVE_READBACK_NOT_STARTED;
        return OAMR_STATUS_INVALID;
    }
    b->readback = OAMR_DRIVE_READBACK_RUNNING;
    return OAMR_STATUS_OK;
}

static oamr_status_t zlac_init(void *ctx, const void *config, uint64_t now_us)
{
    oamr_zlac_backend_t *b = (oamr_zlac_backend_t *)ctx;
    const oamr_zlac_config_t *cfg = (const oamr_zlac_config_t *)config;
    oamr_co_hb_config_t hcfg;
    uint8_t i;

    if (b == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(b, 0, sizeof(*b));
    b->first_bad = ZLAC_NO_FIRST_BAD;
    if (!config_valid(cfg)) {
        return OAMR_STATUS_INVALID;
    }
    b->cfg = *cfg;
    b->pins = oamr_zlac_pinned_table(&b->n_pins);
    if (b->n_pins == 0u || b->n_pins > OAMR_ZLAC_PINNED_MAX ||
        b->n_pins > OAMR_CO_UPL_MAX_ENTRIES) {
        return OAMR_STATUS_INVALID;
    }
    for (i = 0u; i < b->n_pins; ++i) {
        b->objects[i].index = b->pins[i].index;
        b->objects[i].subindex = b->pins[i].subindex;
    }
    hcfg.node_id = cfg->node_id;
    hcfg.timeout_us = cfg->heartbeat_timeout_us;
    b->hb_class = oamr_co_hb_init(&b->hb, &hcfg, now_us);
    if (b->hb_class == OAMR_CO_HB_NOT_CONFIGURED) {
        return OAMR_STATUS_INVALID;
    }
    b->configured = true;
    return OAMR_STATUS_OK;
}

static oamr_status_t zlac_configure(void *ctx, uint64_t now_us)
{
    oamr_zlac_backend_t *b = (oamr_zlac_backend_t *)ctx;

    if (b == NULL || !b->configured) {
        return OAMR_STATUS_INVALID;
    }
    return restart_readback(b, now_us);
}

static oamr_zlac_pin_result_t evaluate_pin(const oamr_zlac_backend_t *b, uint8_t i,
                                           uint64_t now_us, oamr_zlac_pin_report_t *r)
{
    const oamr_zlac_pin_t *pin = &b->pins[i];
    const oamr_co_sample_t *s = oamr_co_upl_sample(&b->sched, i);
    bool fresh;

    (void)memset(r, 0, sizeof(*r));
    if (s == NULL) {
        r->result = OAMR_ZLAC_PIN_RESULT_UNVERIFIED;
        return r->result;
    }
    r->abort_code = s->abort_code;
    fresh = s->status == OAMR_CO_SAMPLE_VALID && now_us >= s->sample_us &&
            now_us - s->sample_us <= b->cfg.readback_max_age_us;
    if (fresh) {
        r->read_valid = true;
        r->value = s->value;
        r->size = s->size;
    }
    if (pin->kind != OAMR_ZLAC_PIN_COMPARE) {
        r->result = OAMR_ZLAC_PIN_RESULT_PENDING;
    } else if (!fresh) {
        r->result = OAMR_ZLAC_PIN_RESULT_UNVERIFIED;
    } else if (!s->size_indicated || s->size != pin->size) {
        r->result = OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH;
    } else if ((s->value & pin->mask) != (pin->expected & pin->mask)) {
        r->result = OAMR_ZLAC_PIN_RESULT_MISMATCH;
    } else {
        r->result = OAMR_ZLAC_PIN_RESULT_MATCH;
    }
    return r->result;
}

static void evaluate_readback(oamr_zlac_backend_t *b, uint64_t now_us)
{
    bool mismatch = false;
    bool unverified = false;
    bool pending = false;
    uint8_t first_mismatch = ZLAC_NO_FIRST_BAD;
    uint8_t first_other = ZLAC_NO_FIRST_BAD;
    oamr_drive_readback_state_t next;
    uint8_t i;

    if (b->readback == OAMR_DRIVE_READBACK_NOT_STARTED) {
        return;
    }
    if (b->sched.cycles == 0u) {
        b->readback = OAMR_DRIVE_READBACK_RUNNING;
        return;
    }
    for (i = 0u; i < b->n_pins; ++i) {
        switch (evaluate_pin(b, i, now_us, &b->pin_reports[i])) {
        case OAMR_ZLAC_PIN_RESULT_MATCH:
            break;
        case OAMR_ZLAC_PIN_RESULT_MISMATCH:
        case OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH:
            mismatch = true;
            if (first_mismatch == ZLAC_NO_FIRST_BAD) {
                first_mismatch = i;
            }
            break;
        case OAMR_ZLAC_PIN_RESULT_PENDING:
            pending = true;
            if (first_other == ZLAC_NO_FIRST_BAD) {
                first_other = i;
            }
            break;
        case OAMR_ZLAC_PIN_RESULT_UNVERIFIED:
        case OAMR_ZLAC_PIN_RESULT_NONE:
        default:
            unverified = true;
            first_other = i < first_other ? i : first_other;
            break;
        }
    }
    if (mismatch) {
        next = OAMR_DRIVE_READBACK_MISMATCH;
        b->first_bad = first_mismatch;
    } else if (unverified) {
        next = OAMR_DRIVE_READBACK_UNVERIFIED;
        b->first_bad = first_other;
    } else if (pending) {
        next = OAMR_DRIVE_READBACK_PENDING;
        b->first_bad = first_other;
    } else {
        next = OAMR_DRIVE_READBACK_MATCH;
        b->first_bad = ZLAC_NO_FIRST_BAD;
    }
    if (next != OAMR_DRIVE_READBACK_MATCH && !b->readback_reported) {
        uint32_t detail = 0u;
        if (b->first_bad != ZLAC_NO_FIRST_BAD) {
            detail = ((uint32_t)b->pins[b->first_bad].index << 8) |
                     (uint32_t)b->pins[b->first_bad].subindex;
        }
        push_fault(b, OAMR_DRIVE_FAULT_READBACK, now_us, detail);
        b->readback_reported = true;
    }
    b->readback = next;
}

static bool sample_fresh(uint64_t sample_us, uint64_t now_us, uint64_t max_age_us)
{
    return sample_us != 0u && now_us >= sample_us && now_us - sample_us <= max_age_us;
}

static bool wheel_valid(const oamr_zlac_backend_t *b, uint8_t w, uint64_t now_us)
{
    const oamr_zlac_wheel_sample_t *s = &b->vel[w];
    float rpm;

    if (!s->valid || !sample_fresh(s->sample_us, now_us, b->cfg.feedback_max_age_us)) {
        return false;
    }
    rpm = fabsf((float)s->raw / (float)b->cfg.units.feedback_divisor);
    return rpm <= b->cfg.max_feedback_rpm;
}

static oamr_status_t zlac_poll(void *ctx, uint64_t now_us)
{
    oamr_zlac_backend_t *b = (oamr_zlac_backend_t *)ctx;
    oamr_co_hb_class_t cls;
    bool left;
    bool right;

    if (b == NULL || !b->configured) {
        return OAMR_STATUS_INVALID;
    }
    /* Held by the safety module: no new upload starts; an outstanding one
     * still completes or times out. */
    if (!b->bus_off && !(b->sdo_hold && b->sched.state == OAMR_CO_UPL_IDLE)) {
        oamr_co_upl_tick(&b->sched, now_us);
    }
    evaluate_readback(b, now_us);

    cls = oamr_co_hb_classify(&b->hb, now_us);
    if (cls == OAMR_CO_HB_LOST && b->hb_class != OAMR_CO_HB_LOST) {
        push_fault(b, OAMR_DRIVE_FAULT_HEARTBEAT_LOST, now_us, 0u);
    }
    if (cls == OAMR_CO_HB_ALIVE) {
        b->hb_was_alive = true;
    }
    b->hb_class = cls;

    left = wheel_valid(b, 0u, now_us);
    right = wheel_valid(b, 1u, now_us);
    if ((b->left_was_valid && !left) || (b->right_was_valid && !right)) {
        push_fault(b, OAMR_DRIVE_FAULT_FEEDBACK_LOST, now_us,
                   (b->left_was_valid && !left ? 1u : 0u) |
                       (b->right_was_valid && !right ? 2u : 0u));
    }
    b->left_was_valid = left;
    b->right_was_valid = right;
    if (b->sw_valid && !sample_fresh(b->last_sw_us, now_us, b->cfg.feedback_max_age_us)) {
        b->sw_valid = false;
    }
    if (b->counts.valid &&
        !sample_fresh(b->counts.sample_us, now_us, b->cfg.feedback_max_age_us)) {
        b->counts.valid = false;
    }
    return OAMR_STATUS_OK;
}

static uint32_t own_inhibit(const oamr_zlac_backend_t *b, uint64_t now_us)
{
    uint32_t inhibit = 0u;

    if (!b->configured) {
        return OAMR_DRIVE_INHIBIT_CONFIG;
    }
    if (b->readback != OAMR_DRIVE_READBACK_MATCH) {
        inhibit |= OAMR_DRIVE_INHIBIT_READBACK;
    }
    if (b->hb_class != OAMR_CO_HB_ALIVE) {
        inhibit |= OAMR_DRIVE_INHIBIT_HEARTBEAT;
    }
    if (b->bus_off) {
        inhibit |= OAMR_DRIVE_INHIBIT_BUS;
    }
    if (b->emcy_active || !b->sw_valid || (b->statusword & OAMR_SW_FAULT) != 0u) {
        inhibit |= OAMR_DRIVE_INHIBIT_FAULT;
    }
    if (!wheel_valid(b, 0u, now_us) || !wheel_valid(b, 1u, now_us)) {
        inhibit |= OAMR_DRIVE_INHIBIT_FEEDBACK;
    }
    return inhibit;
}

static void put_i32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u & 0xFFu);
    p[1] = (uint8_t)((u >> 8) & 0xFFu);
    p[2] = (uint8_t)((u >> 16) & 0xFFu);
    p[3] = (uint8_t)((u >> 24) & 0xFFu);
}

static int32_t get_i32(const uint8_t *p)
{
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                 ((uint32_t)p[3] << 24);
    return (int32_t)u;
}

static int32_t apply_sign(int32_t v, int8_t sign)
{
    /* Wrapping negation: INT32_MIN stays INT32_MIN, no undefined behaviour. */
    return sign < 0 ? (int32_t)((uint32_t)0u - (uint32_t)v) : v;
}

static oamr_status_t zlac_set(void *ctx, const oamr_wheel_speeds_t *wheels, uint64_t now_us)
{
    oamr_zlac_backend_t *b = (oamr_zlac_backend_t *)ctx;
    oamr_co_frame_t f;
    int32_t raw[2] = {0, 0};

    if (b == NULL || !b->configured) {
        return OAMR_STATUS_INVALID;
    }
    if (own_inhibit(b, now_us) != 0u || wheels == NULL) {
        if (wheels != NULL && (wheels->left_rad_s != 0.0f || wheels->right_rad_s != 0.0f)) {
            b->nonzero_target_blocked += 1u;
        }
    } else {
        int32_t l = 0;
        int32_t r = 0;
        if (oamr_drive_units_rad_s_to_target(&b->cfg.units,
                                             wheels->left_rad_s * (float)b->cfg.left_sign,
                                             &l) == OAMR_STATUS_INVALID ||
            oamr_drive_units_rad_s_to_target(&b->cfg.units,
                                             wheels->right_rad_s * (float)b->cfg.right_sign,
                                             &r) == OAMR_STATUS_INVALID) {
            l = 0;
            r = 0;
        }
        raw[0] = l;
        raw[1] = r;
    }
    (void)memset(&f, 0, sizeof(f));
    f.id = oamr_co_cobid(OAMR_CO_COB_RPDO2_BASE, b->cfg.node_id); /* RPDO1 of the drive: 300h */
    f.dlc = 8u;
    put_i32(&f.data[0], raw[0]);
    put_i32(&f.data[4], raw[1]);
    b->last_target_raw[0] = raw[0];
    b->last_target_raw[1] = raw[1];
    if (!zlac_send(b, &f)) {
        return OAMR_STATUS_ERROR;
    }
    b->rpdo_sent += 1u;
    return OAMR_STATUS_OK;
}

static void fill_wheel(const oamr_zlac_backend_t *b, uint8_t w, int8_t sign, uint64_t now_us,
                       oamr_drive_wheel_feedback_t *out)
{
    const oamr_zlac_wheel_sample_t *s = &b->vel[w];

    out->valid = wheel_valid(b, w, now_us);
    out->rad_s = 0.0f;
    out->age_us = (s->sample_us == 0u || now_us < s->sample_us) ? UINT64_MAX
                                                                : now_us - s->sample_us;
    if (out->valid) {
        (void)oamr_drive_units_feedback_to_rad_s(&b->cfg.units, apply_sign(s->raw, sign),
                                                 &out->rad_s);
    }
}

static oamr_status_t zlac_state(void *ctx, uint64_t now_us, oamr_drive_backend_state_t *st)
{
    const oamr_zlac_backend_t *b = (const oamr_zlac_backend_t *)ctx;

    if (st == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(st, 0, sizeof(*st));
    st->profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN;
    st->nmt_state = 0xFFu;
    st->heartbeat_age_us = UINT64_MAX;
    st->left.age_us = UINT64_MAX;
    st->right.age_us = UINT64_MAX;
    if (b == NULL || !b->configured) {
        st->inhibit = OAMR_DRIVE_INHIBIT_CONFIG;
        return OAMR_STATUS_INVALID;
    }
    st->inhibit = own_inhibit(b, now_us);
    st->readback = b->readback;
    if (b->first_bad != ZLAC_NO_FIRST_BAD) {
        st->readback_first_index = b->pins[b->first_bad].index;
        st->readback_first_subindex = b->pins[b->first_bad].subindex;
        st->readback_first_result = (uint8_t)b->pin_reports[b->first_bad].result;
    }
    st->heartbeat_class = (uint8_t)b->hb_class;
    st->heartbeat_alive = b->hb_class == OAMR_CO_HB_ALIVE;
    if (b->hb.seen) {
        st->nmt_state = (uint8_t)b->hb.last_state;
        st->heartbeat_age_us =
            now_us >= b->hb.last_seen_us ? now_us - b->hb.last_seen_us : UINT64_MAX;
    }
    st->statusword_valid = b->sw_valid;
    st->statusword = b->statusword;
    st->cia402_state = b->sw_valid ? (uint8_t)oamr_402_state_from_statusword(b->statusword) : 0u;
    st->bus_off = b->bus_off;
    st->emcy_active = b->emcy_active;
    st->last_emcy_code = b->emcy_code;
    fill_wheel(b, 0u, b->cfg.left_sign, now_us, &st->left);
    fill_wheel(b, 1u, b->cfg.right_sign, now_us, &st->right);
    st->frames_sent = b->frames_sent;
    st->tx_failures = b->tx_failures;
    st->rx_rejected = b->rx_rejected;
    return OAMR_STATUS_OK;
}

static oamr_status_t zlac_counts(void *ctx, oamr_drive_counts_t *counts)
{
    const oamr_zlac_backend_t *b = (const oamr_zlac_backend_t *)ctx;

    if (counts == NULL) {
        return OAMR_STATUS_INVALID;
    }
    if (b == NULL || !b->configured) {
        (void)memset(counts, 0, sizeof(*counts));
        return OAMR_STATUS_INVALID;
    }
    *counts = b->counts;
    return OAMR_STATUS_OK;
}

static bool zlac_pop(void *ctx, oamr_drive_fault_report_t *report)
{
    oamr_zlac_backend_t *b = (oamr_zlac_backend_t *)ctx;

    if (b == NULL || report == NULL || b->fault_count == 0u) {
        return false;
    }
    *report = b->faults[b->fault_head];
    b->fault_head = (uint8_t)((b->fault_head + 1u) % OAMR_ZLAC_FAULT_QUEUE);
    b->fault_count = (uint8_t)(b->fault_count - 1u);
    return true;
}

void oamr_zlac_backend_set_bus_off(oamr_zlac_backend_t *b, bool bus_off, uint64_t now_us)
{
    if (b == NULL || !b->configured) {
        return;
    }
    if (bus_off && !b->bus_off) {
        b->bus_off = true;
        b->bus_off_events += 1u;
        invalidate_feedback(b);
        push_fault(b, OAMR_DRIVE_FAULT_BUS_OFF, now_us, 0u);
    } else if (!bus_off && b->bus_off) {
        b->bus_off = false;
        push_fault(b, OAMR_DRIVE_FAULT_BUS_RECOVERED, now_us, 0u);
        (void)restart_readback(b, now_us);
    }
}

static bool accept_pdo(oamr_zlac_backend_t *b, const oamr_co_frame_t *f, uint8_t dlc,
                       uint64_t last_us, uint64_t now_us)
{
    if (f->dlc != dlc || now_us == 0u || now_us < last_us) {
        b->rx_rejected += 1u;
        return false;
    }
    return true;
}

bool oamr_zlac_backend_on_frame(oamr_zlac_backend_t *b, const oamr_co_frame_t *f,
                                uint64_t now_us)
{
    uint32_t node;

    if (b == NULL || f == NULL || !b->configured || f->extended || f->id > 0x7FFu) {
        return false;
    }
    if (f->dlc > 8u) {
        b->rx_rejected += 1u;
        return false;
    }
    node = b->cfg.node_id;
    if (f->id == OAMR_CO_COB_SDO_TX_BASE + node) {
        (void)oamr_co_upl_on_frame(&b->sched, f, now_us);
        return true;
    }
    if (f->id == OAMR_CO_COB_HEARTBEAT_BASE + node) {
        uint32_t bootups_before = b->hb.bootups;
        (void)oamr_co_hb_on_frame(&b->hb, f, now_us);
        if (b->hb.bootups != bootups_before && b->hb_seen_once) {
            /* The drive restarted: its volatile state is gone. Read back again. */
            push_fault(b, OAMR_DRIVE_FAULT_DRIVE_RESTART, now_us, 0u);
            invalidate_feedback(b);
            (void)restart_readback(b, now_us);
        }
        if (b->hb.seen) {
            b->hb_seen_once = true;
        }
        return true;
    }
    if (f->id == OAMR_CO_COB_EMCY_BASE + node) {
        oamr_co_emcy_t e;
        if (oamr_co_decode_emcy(f, b->cfg.node_id, &e) != OAMR_CO_DEC_OK) {
            b->rx_rejected += 1u;
            return true;
        }
        b->emcy_count += 1u;
        b->emcy_code = e.error_code;
        b->emcy_register = e.error_register;
        if (e.error_code != 0u) {
            if (!b->emcy_active) {
                push_fault(b, OAMR_DRIVE_FAULT_EMCY, now_us,
                           (uint32_t)e.error_code | ((uint32_t)e.error_register << 16));
            }
            b->emcy_active = true;
        } else {
            b->emcy_active = false;
        }
        return true;
    }
    if (f->id == OAMR_CO_COB_TPDO1_BASE + node) { /* drive TPDO0: positions */
        if (accept_pdo(b, f, 8u, b->last_pos_us, now_us)) {
            b->counts.left = apply_sign(get_i32(&f->data[0]), b->cfg.left_sign);
            b->counts.right = apply_sign(get_i32(&f->data[4]), b->cfg.right_sign);
            b->counts.seq += 1u;
            if (b->counts.seq == 0u) {
                b->counts.seq = 1u;
            }
            b->counts.sample_us = now_us;
            b->counts.valid = true;
            b->last_pos_us = now_us;
        }
        return true;
    }
    if (f->id == OAMR_CO_COB_TPDO2_BASE + node) { /* drive TPDO1: velocities */
        if (accept_pdo(b, f, 8u, b->last_vel_us, now_us)) {
            b->vel[0].raw = get_i32(&f->data[0]);
            b->vel[1].raw = get_i32(&f->data[4]);
            b->vel[0].valid = true;
            b->vel[1].valid = true;
            b->vel[0].sample_us = now_us;
            b->vel[1].sample_us = now_us;
            b->last_vel_us = now_us;
        }
        return true;
    }
    if (f->id == OAMR_CO_COB_TPDO3_BASE + node) { /* drive TPDO2: statusword */
        if (accept_pdo(b, f, 2u, b->last_sw_us, now_us)) {
            uint16_t sw = (uint16_t)((uint16_t)f->data[0] | ((uint16_t)f->data[1] << 8));
            if ((sw & OAMR_SW_FAULT) != 0u && (b->statusword & OAMR_SW_FAULT) == 0u) {
                push_fault(b, OAMR_DRIVE_FAULT_STATUSWORD, now_us, sw);
            }
            b->statusword = sw;
            b->sw_valid = true;
            b->last_sw_us = now_us;
        }
        return true;
    }
    return false;
}

const oamr_drive_backend_ops_t oamr_zlac_backend_ops = {
    .profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN,
    .name = "zltech_canopen",
    .init = zlac_init,
    .configure = zlac_configure,
    .poll = zlac_poll,
    .set_wheel_velocities = zlac_set,
    .read_state = zlac_state,
    .read_odometry_counts = zlac_counts,
    .pop_fault = zlac_pop,
};

void oamr_zlac_backend_sdo_hold(oamr_zlac_backend_t *backend, bool hold)
{
    if (backend != NULL) {
        backend->sdo_hold = hold;
    }
}

bool oamr_zlac_backend_sdo_idle(const oamr_zlac_backend_t *backend)
{
    return backend != NULL && backend->configured && backend->sdo_hold &&
           backend->sched.state != OAMR_CO_UPL_BUSY;
}

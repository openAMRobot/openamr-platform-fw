/* SPDX-License-Identifier: MIT */
#include "oamr/zlac_backend.h"

#include "oamr/co_cobid.h"
#include "oamr/co_nmt_emcy.h"
#include "oamr/co_sdo.h"
#include "oamr/co_sdo_download.h"
#include "oamr/zlac_telemetry.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ZLAC_NO_FIRST_BAD 0xFFu
/* CiA 301 NMT command specifiers (000h, DLC 2: specifier, node id). */
#define ZLAC_NMT_START_REMOTE 0x01u
#define ZLAC_NMT_ENTER_PRE_OPERATIONAL 0x80u
/* Opt-in commissioning limits. Retry controller rejections at most twice,
 * 20 ms apart, within a 300 ms submission window. After acceptance, allow
 * 300 ms for confirmation. Never resubmit an accepted NMT request. */
#define ZLAC_NMT_MAX_ATTEMPTS 3u
#define ZLAC_NMT_RETRY_US UINT64_C(20000)
#define ZLAC_NMT_WAIT_US UINT64_C(300000)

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
    case OAMR_ZLAC_PIN_RESULT_REPORTED:
        return "REPORTED";
    default:
        return "unknown";
    }
}

const char *oamr_zlac_cfg_phase_name(oamr_zlac_cfg_phase_t phase)
{
    switch (phase) {
    case OAMR_ZLAC_CFG_READING:
        return "READING";
    case OAMR_ZLAC_CFG_WRITING:
        return "WRITING";
    case OAMR_ZLAC_CFG_OPERATIONAL:
        return "OPERATIONAL";
    case OAMR_ZLAC_CFG_CONFIG_VERIFIED:
        return "CONFIG_VERIFIED";
    case OAMR_ZLAC_CFG_START_SUBMITTED:
        return "START_SUBMITTED";
    case OAMR_ZLAC_CFG_START_TIMEOUT:
        return "START_TIMEOUT";
    case OAMR_ZLAC_CFG_WAIT_PREOP:
        return "WAIT_PREOP";
    case OAMR_ZLAC_CFG_FAILED:
        return "FAILED";
    case OAMR_ZLAC_CFG_HELD:
        return "HELD";
    case OAMR_ZLAC_CFG_HB_WRITE:
        return "HB_WRITE";
    case OAMR_ZLAC_CFG_HB_WAIT:
        return "HB_WAIT";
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

/* Every request of the read-back scheduler goes through here: only
 * initiate-upload (40h) passes. Downloads are sent only by cfg_send_current. */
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
           (!cfg->heartbeat_fallback ||
            (cfg->heartbeat_fallback_ms >= 1u && cfg->heartbeat_fallback_ms <= 65535u)) &&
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
    b->oldest_matching_pin_us = 0u;
    b->readback_restarts += 1u;
    if (oamr_co_upl_init(&b->sched, &ucfg) == OAMR_CO_UPL_NOT_CONFIGURED) {
        b->readback = OAMR_DRIVE_READBACK_NOT_STARTED;
        return OAMR_STATUS_INVALID;
    }
    b->readback = OAMR_DRIVE_READBACK_RUNNING;
    return OAMR_STATUS_OK;
}

static bool size_valid(uint8_t size)
{
    return size == 1u || size == 2u || size == 4u;
}

static uint32_t size_mask(uint8_t size)
{
    return size >= 4u ? 0xFFFFFFFFu : ((1u << (8u * size)) - 1u);
}

static bool ruled_value_valid(const oamr_zlac_ruled_value_t *v)
{
    return !v->enabled || (size_valid(v->size) && (v->value & ~size_mask(v->size)) == 0u);
}

static bool rulings_valid(const oamr_zlac_rulings_t *r)
{
    return ruled_value_valid(&r->comm_loss_ms) && ruled_value_valid(&r->heartbeat_ms) &&
           ruled_value_valid(&r->x0_stop_reaction) && ruled_value_valid(&r->x0_function) &&
           (r->statusword_size == 0u || r->statusword_size == 2u || r->statusword_size == 4u) &&
           (r->speed_resolution_subindex == 0u ||
            ((r->speed_resolution_subindex == 5u || r->speed_resolution_subindex == 6u) &&
             size_valid(r->speed_resolution_size) &&
             (r->speed_resolution_value & ~size_mask(r->speed_resolution_size)) == 0u));
}

static void rule_write(oamr_zlac_pin_t *pin, const oamr_zlac_ruled_value_t *v)
{
    if (v->enabled) {
        pin->kind = OAMR_ZLAC_PIN_COMPARE;
        pin->size = v->size;
        pin->mask = size_mask(v->size);
        pin->expected = v->value;
        pin->write = true;
    }
}

/* Apply the named ruling options to the private copy of the pinned table.
 * Entries are found by index and sub-index; an option for an entry that is
 * not PENDING in the table is ignored (the ruling is already in the table). */
static void apply_rulings(oamr_zlac_backend_t *b)
{
    const oamr_zlac_rulings_t *r = &b->cfg.rulings;
    uint8_t i;

    for (i = 0u; i < b->n_pins; ++i) {
        oamr_zlac_pin_t *pin = &b->pin_table[i];
        if (pin->kind != OAMR_ZLAC_PIN_PENDING) {
            continue;
        }
        if (pin->index == 0x2000u && pin->subindex == 0u) {
            rule_write(pin, &r->comm_loss_ms);
        } else if (pin->index == 0x1017u && pin->subindex == 0u) {
            rule_write(pin, &r->heartbeat_ms);
        } else if (pin->index == 0x2026u && pin->subindex == 3u) {
            rule_write(pin, &r->x0_stop_reaction);
        } else if (pin->index == 0x2030u && pin->subindex == 2u) {
            rule_write(pin, &r->x0_function);
        } else if (pin->index == 0x6041u && pin->subindex == 0u && r->statusword_size != 0u) {
            pin->kind = OAMR_ZLAC_PIN_COMPARE; /* width only: every value matches */
            pin->size = r->statusword_size;
            pin->mask = 0u;
            pin->expected = 0u;
        } else if (pin->index == 0x2026u && (pin->subindex == 5u || pin->subindex == 6u) &&
                   r->speed_resolution_subindex != 0u) {
            if (pin->subindex == r->speed_resolution_subindex) {
                pin->kind = OAMR_ZLAC_PIN_COMPARE;
                pin->size = r->speed_resolution_size;
                pin->mask = size_mask(r->speed_resolution_size);
                pin->expected = r->speed_resolution_value;
            } else {
                pin->kind = OAMR_ZLAC_PIN_REPORT;
            }
        }
    }
}

static void cfg_reset(oamr_zlac_backend_t *b, oamr_zlac_cfg_phase_t phase)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;

    c->phase = phase;
    c->n_steps = 0u;
    c->step = 0u;
    c->verifying = false;
    c->outstanding = false;
    c->attempt = 0u;
    c->tx_deferred_us = 0u;
    c->write_rounds = 0u;
    c->decided_cycle = 0u;
    c->nmt_window_us = 0u;
    c->nmt_attempt_us = 0u;
    c->nmt_submitted_us = 0u;
    c->nmt_attempts = 0u;
    c->fb_tried = false;
    c->fb_wait_us = 0u;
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
    if (!rulings_valid(&cfg->rulings)) {
        return OAMR_STATUS_INVALID;
    }
    b->cfg = *cfg;
    {
        const oamr_zlac_pin_t *table = oamr_zlac_pinned_table(&b->n_pins);
        if (b->n_pins == 0u || b->n_pins > OAMR_ZLAC_PINNED_MAX ||
            b->n_pins > OAMR_CO_UPL_MAX_ENTRIES) {
            return OAMR_STATUS_INVALID;
        }
        (void)memcpy(b->pin_table, table, (size_t)b->n_pins * sizeof(table[0]));
    }
    if (cfg->n_extra_pins != 0u) {
        uint8_t k;
        const uint8_t n_base = b->n_pins; /* entries of the pinned table: only these can be replaced */

        if (cfg->extra_pins == NULL) {
            return OAMR_STATUS_INVALID;
        }
        for (k = 0u; k < cfg->n_extra_pins; ++k) {
            const oamr_zlac_pin_t *e = &cfg->extra_pins[k];
            uint8_t j;
            bool replaced = false;

            if (e->kind != OAMR_ZLAC_PIN_COMPARE && e->kind != OAMR_ZLAC_PIN_PENDING &&
                e->kind != OAMR_ZLAC_PIN_REPORT) {
                return OAMR_STATUS_INVALID;
            }
            if (e->kind == OAMR_ZLAC_PIN_COMPARE) {
                if (!size_valid(e->size) || (e->expected & ~size_mask(e->size)) != 0u ||
                    (e->mask & ~size_mask(e->size)) != 0u) {
                    return OAMR_STATUS_INVALID;
                }
            } else if ((e->size != 0u && !size_valid(e->size)) || e->expected != 0u || e->mask != 0u || e->write) {
                /* PENDING and REPORT entries are read and reported, never compared or written: they hold no value. */
                return OAMR_STATUS_INVALID;
            }
            for (j = 0u; j < b->n_pins; ++j) {
                if (b->pin_table[j].index == e->index && b->pin_table[j].subindex == e->subindex) {
                    /* Only a PENDING entry of the pinned table is a ruling slot; a pinned COMPARE entry, and an entry
                     * that an earlier extra already set, cannot be replaced. */
                    if (j >= n_base || b->pin_table[j].kind != OAMR_ZLAC_PIN_PENDING) {
                        return OAMR_STATUS_INVALID;
                    }
                    b->pin_table[j] = *e;
                    replaced = true;
                    break;
                }
            }
            if (!replaced) {
                if (b->n_pins >= OAMR_ZLAC_PINNED_MAX || b->n_pins >= OAMR_CO_UPL_MAX_ENTRIES) {
                    return OAMR_STATUS_INVALID;
                }
                b->pin_table[b->n_pins] = *e;
                b->n_pins = (uint8_t)(b->n_pins + 1u);
            }
        }
    }
    apply_rulings(b);
    b->pins = b->pin_table;
    cfg_reset(b, OAMR_ZLAC_CFG_READING);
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
    cfg_reset(b, OAMR_ZLAC_CFG_READING);
    return restart_readback(b, now_us);
}

bool oamr_zlac_backend_reconfigure(oamr_zlac_backend_t *b, uint64_t now_us)
{
    if (b == NULL || !b->configured || b->bus_off) {
        return false;
    }
    cfg_reset(b, OAMR_ZLAC_CFG_READING);
    return restart_readback(b, now_us) == OAMR_STATUS_OK;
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
    if (pin->kind == OAMR_ZLAC_PIN_REPORT) {
        r->result = OAMR_ZLAC_PIN_RESULT_REPORTED;
    } else if (pin->kind != OAMR_ZLAC_PIN_COMPARE) {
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
    uint64_t oldest = now_us;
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
        case OAMR_ZLAC_PIN_RESULT_MATCH: {
            uint64_t stamp = oamr_co_upl_sample(&b->sched, i)->sample_us;
            if (stamp < oldest) {
                oldest = stamp;
            }
            break;
        }
        case OAMR_ZLAC_PIN_RESULT_REPORTED:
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
    b->oldest_matching_pin_us = oldest;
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

/* ---- Configuration sequence (options configure_drive, start_drive_nmt) ---- */

static bool send_nmt(oamr_zlac_backend_t *b, uint8_t specifier)
{
    oamr_co_frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = OAMR_CO_COB_NMT;
    f.dlc = 2u;
    f.data[0] = specifier;
    f.data[1] = b->cfg.node_id;
    return zlac_send(b, &f);
}

static void cfg_fail(oamr_zlac_backend_t *b, uint8_t reason, uint16_t index, uint8_t sub,
                     uint32_t abort_code, uint32_t read_value, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;

    c->phase = OAMR_ZLAC_CFG_FAILED;
    c->outstanding = false;
    c->failures += 1u;
    c->fail_reason = reason;
    c->fail_index = index;
    c->fail_subindex = sub;
    c->fail_abort_code = abort_code;
    c->fail_read_value = read_value;
    push_fault(b, OAMR_DRIVE_FAULT_READBACK, now_us, ((uint32_t)index << 8) | (uint32_t)sub);
}

static bool is_pdo_map(uint16_t index)
{
    return (index >= 0x1600u && index <= 0x17FFu) || (index >= 0x1A00u && index <= 0x1BFFu);
}

static bool add_step(oamr_zlac_cfg_state_t *c, uint16_t index, uint8_t sub, uint8_t size,
                     uint32_t value)
{
    if (c->n_steps >= OAMR_ZLAC_MAX_WRITE_STEPS) {
        return false;
    }
    c->steps[c->n_steps].index = index;
    c->steps[c->n_steps].subindex = sub;
    c->steps[c->n_steps].size = size;
    c->steps[c->n_steps].value = value;
    c->n_steps = (uint8_t)(c->n_steps + 1u);
    return true;
}

static bool mapping_queued(const oamr_zlac_cfg_state_t *c, uint16_t index)
{
    uint8_t i;

    for (i = 0u; i < c->n_steps; ++i) {
        if (c->steps[i].index == index) {
            return true;
        }
    }
    return false;
}

/* A PDO mapping is rewritten as a whole (CiA 301): count 0, entries, count. */
static bool add_mapping(oamr_zlac_backend_t *b, uint16_t index)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;
    const oamr_zlac_pin_t *count = NULL;
    uint8_t i;

    for (i = 0u; i < b->n_pins; ++i) {
        if (b->pins[i].index == index && b->pins[i].subindex == 0u && b->pins[i].write) {
            count = &b->pins[i];
        }
    }
    if (count == NULL || !add_step(c, index, 0u, count->size, 0u)) {
        return false;
    }
    for (i = 0u; i < b->n_pins; ++i) {
        const oamr_zlac_pin_t *p = &b->pins[i];
        if (p->index == index && p->subindex != 0u) {
            if (!p->write || !add_step(c, index, p->subindex, p->size, p->expected)) {
                return false;
            }
        }
    }
    return add_step(c, index, 0u, count->size, count->expected);
}

/* Build the write list from the last full read-back cycle. Returns false
 * (sequence failed) when a differing entry has no owner value. */
static bool build_steps(oamr_zlac_backend_t *b, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;
    uint8_t i;

    c->n_steps = 0u;
    for (i = 0u; i < b->n_pins; ++i) {
        const oamr_zlac_pin_t *p = &b->pins[i];
        oamr_zlac_pin_result_t r = b->pin_reports[i].result;
        if (r != OAMR_ZLAC_PIN_RESULT_MISMATCH && r != OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH) {
            continue;
        }
        if (!p->write || r == OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH) {
            cfg_fail(b, OAMR_ZLAC_CFG_FAIL_NOT_WRITABLE, p->index, p->subindex, 0u,
                     b->pin_reports[i].value, now_us);
            return false;
        }
        if (is_pdo_map(p->index)) {
            if (!mapping_queued(c, p->index) && !add_mapping(b, p->index)) {
                cfg_fail(b, OAMR_ZLAC_CFG_FAIL_STEPS, p->index, p->subindex, 0u, 0u, now_us);
                return false;
            }
        } else if (!add_step(c, p->index, p->subindex, p->size, p->expected)) {
            cfg_fail(b, OAMR_ZLAC_CFG_FAIL_STEPS, p->index, p->subindex, 0u, 0u, now_us);
            return false;
        }
    }
    return true;
}

static bool ordered_tx_ready(const oamr_zlac_backend_t *b)
{
    return b->cfg.ordered_tx_ready == NULL || b->cfg.ordered_tx_ready(b->cfg.send_ctx);
}

static void tick_readback(oamr_zlac_backend_t *b, uint64_t now_us)
{
    if (!ordered_tx_ready(b)) {
        return;
    }
    /* The pause (option, off at 0) applies to starting the next request only; a request in flight keeps its timeout and retries. */
    if (b->cfg.readback_min_interval_us != 0u && b->sched.state == OAMR_CO_UPL_IDLE && b->sched.sent_us != 0u &&
        now_us >= b->sched.sent_us && now_us - b->sched.sent_us < b->cfg.readback_min_interval_us) {
        return;
    }
    oamr_co_upl_tick(&b->sched, now_us);
}

static void cfg_send_current(oamr_zlac_backend_t *b, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;
    const oamr_zlac_write_step_t *st = &c->steps[c->step];
    oamr_co_frame_t f;
    bool ok;

    if (c->verifying) {
        ok = oamr_co_sdo_encode_upload_request(b->cfg.node_id, st->index, st->subindex, &f);
    } else {
        ok = oamr_co_sdo_encode_download_expedited(b->cfg.node_id, st->index, st->subindex,
                                                   st->value, st->size, &f);
    }
    bool ready = ordered_tx_ready(b);
    ok = ok && ready && zlac_send(b, &f);
    if (!ok && (!ready || !ordered_tx_ready(b))) {
        if (c->tx_deferred_us == 0u) {
            c->tx_deferred_us = now_us;
        } else if (now_us - c->tx_deferred_us >= b->cfg.sdo_timeout_us) {
            cfg_fail(b, OAMR_ZLAC_CFG_FAIL_TX, st->index, st->subindex, 0u, 0u, now_us);
        }
        return;
    }
    c->tx_deferred_us = 0u;
    c->attempt = (uint8_t)(c->attempt + 1u);
    if (!ok) {
        if (c->attempt > b->cfg.sdo_retries) {
            cfg_fail(b, OAMR_ZLAC_CFG_FAIL_TX, st->index, st->subindex, 0u, 0u, now_us);
        }
        return;
    }
    if (c->verifying) {
        b->sdo_requests_sent += 1u;
    } else {
        c->downloads_sent += 1u;
    }
    c->outstanding = true;
    c->sent_us = now_us;
}

static void cfg_tick_writing(oamr_zlac_backend_t *b, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;

    if (c->outstanding) {
        if (now_us >= c->sent_us && now_us - c->sent_us < b->cfg.sdo_timeout_us) {
            return;
        }
        c->outstanding = false;
        if (c->attempt > b->cfg.sdo_retries) {
            cfg_fail(b, OAMR_ZLAC_CFG_FAIL_TIMEOUT, c->steps[c->step].index,
                     c->steps[c->step].subindex, 0u, 0u, now_us);
            return;
        }
    }
    if (c->step >= c->n_steps) {
        if (c->phase == OAMR_ZLAC_CFG_HB_WRITE) {
            /* The heartbeat fallback's 1017h is written and read back: now the heartbeat has to start. */
            c->phase = OAMR_ZLAC_CFG_HB_WAIT;
            c->fb_wait_us = now_us;
            return;
        }
        /* Every write read back equal: read the whole table again. */
        c->phase = OAMR_ZLAC_CFG_READING;
        c->decided_cycle = 0u;
        (void)restart_readback(b, now_us);
        return;
    }
    cfg_send_current(b, now_us);
}

static void cfg_step_done(oamr_zlac_cfg_state_t *c)
{
    c->outstanding = false;
    c->attempt = 0u;
}

static void cfg_on_sdo(oamr_zlac_backend_t *b, const oamr_co_frame_t *f, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;
    const oamr_zlac_write_step_t *st;

    if (!c->outstanding || c->step >= c->n_steps || now_us < c->sent_us ||
        now_us - c->sent_us >= b->cfg.sdo_timeout_us) {
        c->late_or_wrong += 1u;
        return;
    }
    st = &c->steps[c->step];
    if (c->verifying) {
        oamr_co_sdo_response_t r;
        switch (
            oamr_co_sdo_decode_upload_response(f, b->cfg.node_id, st->index, st->subindex, &r)) {
        case OAMR_CO_SDO_RX_OK:
            if (!r.size_indicated || r.size != st->size ||
                (r.value & size_mask(st->size)) != (st->value & size_mask(st->size))) {
                cfg_fail(b, OAMR_ZLAC_CFG_FAIL_VERIFY, st->index, st->subindex, 0u, r.value,
                         now_us);
                return;
            }
            c->verify_ok += 1u;
            c->verifying = false;
            cfg_step_done(c);
            c->step = (uint8_t)(c->step + 1u);
            return;
        case OAMR_CO_SDO_RX_ABORT:
            cfg_fail(b, OAMR_ZLAC_CFG_FAIL_ABORT, st->index, st->subindex, r.abort_code, 0u,
                     now_us);
            return;
        default:
            c->late_or_wrong += 1u;
            return;
        }
    } else {
        uint32_t code = 0u;
        switch (oamr_co_sdo_decode_download_response(f, b->cfg.node_id, st->index,
                                                     st->subindex, &code)) {
        case OAMR_CO_SDO_DL_OK:
            c->downloads_ok += 1u;
            c->verifying = true;
            cfg_step_done(c);
            return;
        case OAMR_CO_SDO_DL_ABORT:
            cfg_fail(b, OAMR_ZLAC_CFG_FAIL_ABORT, st->index, st->subindex, code, 0u, now_us);
            return;
        default:
            c->late_or_wrong += 1u;
            return;
        }
    }
}

static bool fresh_heartbeat(const oamr_zlac_backend_t *b, oamr_co_nmt_state_t state,
                            uint64_t now_us)
{
    return b->hb.seen && b->hb.last_state == state && now_us >= b->hb.last_seen_us &&
           now_us - b->hb.last_seen_us < b->cfg.heartbeat_timeout_us;
}

static void cfg_tick_nmt(oamr_zlac_backend_t *b, bool start, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;
    oamr_co_nmt_state_t expected = start ? OAMR_CO_NMT_OPERATIONAL :
                                        OAMR_CO_NMT_PRE_OPERATIONAL;
    bool submitted = c->nmt_submitted_us != 0u;
    uint8_t reason;

    if (fresh_heartbeat(b, expected, now_us) &&
        ((!start && !submitted) ||
         (submitted && b->hb.last_seen_us > c->nmt_submitted_us &&
          b->hb.last_seen_us - c->nmt_submitted_us < ZLAC_NMT_WAIT_US))) {
        c->phase = start ? OAMR_ZLAC_CFG_OPERATIONAL : OAMR_ZLAC_CFG_WRITING;
        return;
    }
    if (submitted) {
        if (now_us - c->nmt_submitted_us < ZLAC_NMT_WAIT_US) {
            return;
        }
        reason = start ? OAMR_ZLAC_CFG_FAIL_START_CONFIRM : OAMR_ZLAC_CFG_FAIL_PREOP_CONFIRM;
    } else if (now_us - c->nmt_window_us >= ZLAC_NMT_WAIT_US ||
               c->nmt_attempts >= ZLAC_NMT_MAX_ATTEMPTS) {
        reason = OAMR_ZLAC_CFG_FAIL_TX;
    } else {
        if (c->nmt_attempts != 0u && now_us - c->nmt_attempt_us < ZLAC_NMT_RETRY_US) {
            return;
        }
        c->nmt_attempts += 1u;
        c->nmt_attempt_us = now_us;
        if (send_nmt(b, start ? ZLAC_NMT_START_REMOTE : ZLAC_NMT_ENTER_PRE_OPERATIONAL)) {
            c->nmt_submitted_us = b->cfg.submission_us != NULL ?
                b->cfg.submission_us(b->cfg.send_ctx) : now_us;
            if (start) {
                c->nmt_start_sent += 1u;
                c->phase = OAMR_ZLAC_CFG_START_SUBMITTED;
            } else {
                c->nmt_preop_sent += 1u;
            }
        }
        return;
    }
    cfg_fail(b, reason, 0u, 0u, 0u, 0u, now_us);
    if (start) {
        c->phase = OAMR_ZLAC_CFG_START_TIMEOUT;
    }
}

static void cfg_open_nmt_window(oamr_zlac_cfg_state_t *c, uint64_t now_us)
{
    c->nmt_window_us = now_us;
    c->nmt_attempts = 0u;
    c->nmt_submitted_us = 0u;
}

static bool find_pin(const oamr_zlac_backend_t *b, uint16_t index, uint8_t sub, uint8_t *at)
{
    uint8_t i;

    for (i = 0u; i < b->n_pins; ++i) {
        if (b->pins[i].index == index && b->pins[i].subindex == sub) {
            *at = i;
            return true;
        }
    }
    return false;
}

/* The heartbeat fallback is wanted when the drive's heartbeat is absent or stale, or its 1017h differs from the period to write. */
static bool fallback_wanted(const oamr_zlac_backend_t *b, uint64_t now_us)
{
    uint8_t hb_pin;

    if (!b->cfg.heartbeat_fallback || b->cfgseq.fb_tried) {
        return false;
    }
    if (!b->hb.seen || now_us < b->hb.last_seen_us ||
        now_us - b->hb.last_seen_us >= b->cfg.heartbeat_timeout_us) {
        return true;
    }
    return find_pin(b, 0x1017u, 0u, &hb_pin) && b->pin_reports[hb_pin].result == OAMR_ZLAC_PIN_RESULT_MISMATCH;
}

/* (a) the identity must have read back as the expected device, (b) 1017h is written to RAM and read back, (c) see cfg_tick_hb_wait. */
static void fallback_start(oamr_zlac_backend_t *b, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;
    uint8_t id_pin;
    uint8_t hb_pin;

    c->fb_tried = true;
    if (!find_pin(b, 0x1018u, 1u, &id_pin) || b->pin_reports[id_pin].result != OAMR_ZLAC_PIN_RESULT_MATCH) {
        cfg_fail(b, OAMR_ZLAC_CFG_FAIL_IDENTITY, 0x1018u, 1u, 0u,
                 find_pin(b, 0x1018u, 1u, &id_pin) ? b->pin_reports[id_pin].value : 0u, now_us);
        return;
    }
    if (!find_pin(b, 0x1017u, 0u, &hb_pin) || !b->pins[hb_pin].write || b->pins[hb_pin].size == 0u) {
        cfg_fail(b, OAMR_ZLAC_CFG_FAIL_HB_FALLBACK, 0x1017u, 0u, 0u, 0u, now_us);
        return;
    }
    c->n_steps = 0u;
    if (!add_step(c, 0x1017u, 0u, b->pins[hb_pin].size, b->cfg.heartbeat_fallback_ms)) {
        cfg_fail(b, OAMR_ZLAC_CFG_FAIL_STEPS, 0x1017u, 0u, 0u, 0u, now_us);
        return;
    }
    c->step = 0u;
    c->verifying = false;
    cfg_step_done(c);
    c->phase = OAMR_ZLAC_CFG_HB_WRITE;
}

/* (c) A heartbeat must arrive within 3 periods of the verified write; then the normal sequence goes on (a new read-back cycle and decision). */
static void cfg_tick_hb_wait(oamr_zlac_backend_t *b, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;

    if (b->hb.seen && b->hb.last_seen_us > c->fb_wait_us) {
        c->phase = OAMR_ZLAC_CFG_READING;
        c->decided_cycle = 0u;
        (void)restart_readback(b, now_us);
        return;
    }
    if (now_us < c->fb_wait_us ||
        now_us - c->fb_wait_us >= (uint64_t)3u * (uint64_t)b->cfg.heartbeat_fallback_ms * 1000u) {
        cfg_fail(b, OAMR_ZLAC_CFG_FAIL_HB_FALLBACK, 0x1017u, 0u, 0u, 0u, now_us);
    }
}

/* After each completed full read-back cycle in READING: start, write or wait.
 * One write round per configuration; a mismatch after it fails. */
static void cfg_decide(oamr_zlac_backend_t *b, uint64_t now_us)
{
    oamr_zlac_cfg_state_t *c = &b->cfgseq;

    if (c->phase != OAMR_ZLAC_CFG_READING || b->sched.cycles == 0u ||
        b->sched.cycles == c->decided_cycle) {
        return;
    }
    c->decided_cycle = b->sched.cycles;
    if (b->readback == OAMR_DRIVE_READBACK_MATCH) {
        c->phase = OAMR_ZLAC_CFG_CONFIG_VERIFIED;
        cfg_open_nmt_window(c, now_us);
        return;
    }
    if (!b->cfg.configure_drive || b->readback != OAMR_DRIVE_READBACK_MISMATCH) {
        return; /* PENDING or UNVERIFIED: keep reading and reporting */
    }
    if (c->write_rounds > 0u) {
        uint8_t i = b->first_bad;
        bool known = i < b->n_pins;
        cfg_fail(b, OAMR_ZLAC_CFG_FAIL_VERIFY, known ? b->pins[i].index : 0u,
                 known ? b->pins[i].subindex : 0u, 0u, known ? b->pin_reports[i].value : 0u,
                 now_us);
        return;
    }
    if (!build_steps(b, now_us) || c->n_steps == 0u) {
        return;
    }
    if (fallback_wanted(b, now_us)) {
        fallback_start(b, now_us);
        return;
    }
    c->write_rounds = (uint8_t)(c->write_rounds + 1u);
    c->step = 0u;
    c->verifying = false;
    cfg_step_done(c);
    c->phase = OAMR_ZLAC_CFG_WAIT_PREOP;
    cfg_open_nmt_window(c, now_us);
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
    if (!b->bus_off) {
        switch (b->cfgseq.phase) {
        case OAMR_ZLAC_CFG_WRITING:
            if (fresh_heartbeat(b, OAMR_CO_NMT_PRE_OPERATIONAL, now_us)) {
                cfg_tick_writing(b, now_us);
            } else {
                cfg_fail(b, OAMR_ZLAC_CFG_FAIL_PREOP_CONFIRM, 0u, 0u, 0u, 0u, now_us);
            }
            break;
        case OAMR_ZLAC_CFG_WAIT_PREOP:
            cfg_tick_nmt(b, false, now_us);
            break;
        case OAMR_ZLAC_CFG_HB_WRITE:
            cfg_tick_writing(b, now_us); /* no heartbeat needed: that is what this phase brings about */
            break;
        case OAMR_ZLAC_CFG_HB_WAIT:
            cfg_tick_hb_wait(b, now_us);
            break;
        case OAMR_ZLAC_CFG_CONFIG_VERIFIED:
            if (b->cfg.start_drive_nmt) {
                cfg_tick_nmt(b, true, now_us);
                break;
            }
            tick_readback(b, now_us);
            break;
        case OAMR_ZLAC_CFG_START_SUBMITTED:
            cfg_tick_nmt(b, true, now_us);
            break;
        default:
            tick_readback(b, now_us);
            break;
        }
    }
    if (b->cfgseq.phase != OAMR_ZLAC_CFG_WRITING && b->cfgseq.phase != OAMR_ZLAC_CFG_HB_WRITE &&
        b->cfgseq.phase != OAMR_ZLAC_CFG_HB_WAIT) {
        evaluate_readback(b, now_us);
        cfg_decide(b, now_us);
    }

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
    if (b->cfgseq.phase == OAMR_ZLAC_CFG_HELD || b->cfgseq.phase == OAMR_ZLAC_CFG_FAILED ||
        b->cfgseq.phase == OAMR_ZLAC_CFG_START_TIMEOUT ||
        (b->cfg.start_drive_nmt && (b->cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL ||
                                  !fresh_heartbeat(b, OAMR_CO_NMT_OPERATIONAL, now_us)))) {
        inhibit |= OAMR_DRIVE_INHIBIT_CONFIG;
    }
    if (b->readback != OAMR_DRIVE_READBACK_MATCH ||
        !sample_fresh(b->oldest_matching_pin_us, now_us, b->cfg.readback_max_age_us)) {
        inhibit |= OAMR_DRIVE_INHIBIT_READBACK;
    }
    if (!b->hb.seen || now_us < b->hb.last_seen_us ||
        now_us - b->hb.last_seen_us >= b->cfg.heartbeat_timeout_us) {
        inhibit |= OAMR_DRIVE_INHIBIT_HEARTBEAT;
    }
    if (b->bus_off || b->bus_start_failed || b->bus_error_passive || b->bus_tx_failed ||
        b->target_tx_fail_streak >= 3u) {
        inhibit |= OAMR_DRIVE_INHIBIT_BUS;
    }
    if (b->emcy_active || !b->sw_valid ||
        !sample_fresh(b->last_sw_us, now_us, b->cfg.feedback_max_age_us) ||
        (b->statusword & OAMR_SW_FAULT) != 0u) {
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
        if (!b->bus_off && b->target_tx_fail_streak < 3u) {
            b->target_tx_fail_streak += 1u;
        }
        return OAMR_STATUS_ERROR;
    }
    b->target_tx_fail_streak = 0u;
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
    st->statusword_valid = b->sw_valid &&
        sample_fresh(b->last_sw_us, now_us, b->cfg.feedback_max_age_us);
    st->statusword = b->statusword;
    st->statusword_us = st->statusword_valid ? b->last_sw_us : 0u;
    st->session_generation = b->session_generation;
    st->cia402_state = st->statusword_valid ? (uint8_t)oamr_402_state_from_statusword(b->statusword) : 0u;
    st->bus_off = b->bus_off;
    st->bus_start_failed = b->bus_start_failed;
    st->bus_error_passive = b->bus_error_passive;
    st->bus_tx_failed = b->bus_tx_failed || b->target_tx_fail_streak >= 3u;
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

static void hold_session(oamr_zlac_backend_t *b, uint64_t now_us)
{
    oamr_co_hb_config_t hcfg = b->hb.cfg;

    b->session_us = now_us;
    b->session_generation += 1u;
    b->hb_class = oamr_co_hb_init(&b->hb, &hcfg, now_us);
    invalidate_feedback(b);
    cfg_reset(b, OAMR_ZLAC_CFG_HELD);
    (void)restart_readback(b, now_us);
}

void oamr_zlac_backend_set_transport_health(oamr_zlac_backend_t *b, bool start_failed,
                                          bool error_passive, bool tx_failed)
{
    if (b != NULL && b->configured) {
        b->bus_start_failed = start_failed;
        b->bus_error_passive = error_passive;
        b->bus_tx_failed = tx_failed;
    }
}

void oamr_zlac_backend_set_bus_off(oamr_zlac_backend_t *b, bool bus_off, uint64_t now_us)
{
    if (b == NULL || !b->configured) {
        return;
    }
    if (bus_off && !b->bus_off) {
        b->bus_off = true;
        b->bus_off_events += 1u;
        hold_session(b, now_us);
        push_fault(b, OAMR_DRIVE_FAULT_BUS_OFF, now_us, 0u);
    } else if (!bus_off && b->bus_off) {
        b->bus_off = false;
        push_fault(b, OAMR_DRIVE_FAULT_BUS_RECOVERED, now_us, 0u);
        hold_session(b, now_us);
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
    if (b->bus_off || now_us < b->session_us) {
        return false;
    }
    node = b->cfg.node_id;
    if (f->id == OAMR_CO_COB_SDO_TX_BASE + node) {
        if (b->cfgseq.phase == OAMR_ZLAC_CFG_WRITING || b->cfgseq.phase == OAMR_ZLAC_CFG_HB_WRITE) {
            cfg_on_sdo(b, f, now_us);
        } else if (now_us >= b->sched.sent_us &&
                   now_us - b->sched.sent_us < b->cfg.sdo_timeout_us) {
            (void)oamr_co_upl_on_frame(&b->sched, f, now_us);
        }
        return true;
    }
    if (f->id == OAMR_CO_COB_HEARTBEAT_BASE + node) {
        uint32_t bootups_before = b->hb.bootups;
        (void)oamr_co_hb_on_frame(&b->hb, f, now_us);
        if (b->hb.bootups != bootups_before) {
            push_fault(b, OAMR_DRIVE_FAULT_DRIVE_RESTART, now_us, 0u);
            hold_session(b, now_us);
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

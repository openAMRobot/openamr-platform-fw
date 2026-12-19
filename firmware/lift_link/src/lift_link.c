/* SPDX-License-Identifier: MIT */
/* LANE H, needs two human approvals, one of them Evans. See lift_link.h. */
#include "oamr/lift_link.h"

#include "oamr/co_cobid.h"
#include "oamr/co_nmt_emcy.h"

#include <string.h>

static const char *const reason_names[OAMR_LIFT_REASON_COUNT] = {
    "NONE",           "UNKNOWN",         "BASE_MOVING",         "BASE_FEEDBACK_INVALID", "ARM_STATUS_MISSING", "ARM_STATUS_STALE",
    "ARM_POSE_UNSAFE", "ARM_MOTION_ACTIVE", "ARM_CONTROLLER_FAULT", "BASE_FAULT",            "CTL017_LINK_LOST"};

const char *oamr_lift_reason_name(oamr_lift_reason_t reason)
{
    return ((unsigned)reason < (unsigned)OAMR_LIFT_REASON_COUNT) ? reason_names[reason] : "INVALID";
}

oamr_lift_reason_t oamr_lift_reason_from_permit(oamr_permit_reason_t reason, bool unknown_hold)
{
    if (reason == OAMR_PERMIT_OK) {
        return OAMR_LIFT_REASON_NONE;
    }
    if (unknown_hold) {
        return OAMR_LIFT_REASON_UNKNOWN;
    }
    switch (reason) {
    case OAMR_PERMIT_BASE_FEEDBACK_INVALID:
        return OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID;
    case OAMR_PERMIT_BASE_MOVING:
    case OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED:
        return OAMR_LIFT_REASON_BASE_MOVING;
    case OAMR_PERMIT_ARM_STATUS_MISSING:
        return OAMR_LIFT_REASON_ARM_STATUS_MISSING;
    case OAMR_PERMIT_ARM_STATUS_STALE:
        return OAMR_LIFT_REASON_ARM_STATUS_STALE;
    case OAMR_PERMIT_ARM_CONTROLLER_FAULT:
        return OAMR_LIFT_REASON_ARM_CONTROLLER_FAULT;
    case OAMR_PERMIT_ARM_MOTION_ACTIVE:
        return OAMR_LIFT_REASON_ARM_MOTION_ACTIVE;
    case OAMR_PERMIT_ARM_POSE_UNSAFE:
        return OAMR_LIFT_REASON_ARM_POSE_UNSAFE;
    case OAMR_PERMIT_BASE_FAULT:
        return OAMR_LIFT_REASON_BASE_FAULT;
    case OAMR_PERMIT_CTL017_LINK_LOST:
        return OAMR_LIFT_REASON_CTL017_LINK_LOST;
    case OAMR_PERMIT_BOOT:
    case OAMR_PERMIT_NOT_CONFIGURED:
    case OAMR_PERMIT_OK:
    case OAMR_PERMIT_REASON_COUNT:
    default:
        return OAMR_LIFT_REASON_UNKNOWN;
    }
}

void oamr_lift_permit_encode(uint8_t out[OAMR_LIFT_PERMIT_LEN], bool permit, uint16_t boot_id, uint16_t sequence, oamr_lift_reason_t reason)
{
    out[0] = permit ? 1u : 0u;
    out[1] = (uint8_t)(boot_id & 0xFFu);
    out[2] = (uint8_t)(boot_id >> 8);
    out[3] = (uint8_t)(sequence & 0xFFu);
    out[4] = (uint8_t)(sequence >> 8);
    out[5] = (uint8_t)reason;
}

bool oamr_lift_permit_decode(const uint8_t *data, uint8_t dlc, bool *permit, uint16_t *boot_id, uint16_t *sequence, uint8_t *reason)
{
    if (data == NULL || dlc < OAMR_LIFT_PERMIT_LEN) {
        return false;
    }
    *permit = (data[0] == 1u);
    *boot_id = (uint16_t)((uint16_t)data[1] | (uint16_t)((uint16_t)data[2] << 8));
    *sequence = (uint16_t)((uint16_t)data[3] | (uint16_t)((uint16_t)data[4] << 8));
    *reason = data[5];
    return dlc == OAMR_LIFT_PERMIT_LEN && data[0] <= 1u;
}

bool oamr_lift_link_init(oamr_lift_link_t *l, const oamr_lift_link_cfg_t *cfg, uint64_t now_us)
{
    oamr_co_hb_config_t hb;

    memset(l, 0, sizeof(*l));
    l->reason = (uint8_t)OAMR_LIFT_REASON_UNKNOWN;
    l->status.cmd_result = 0xFFu;
    if (cfg == NULL) {
        return false;
    }
    l->cfg = *cfg;
    if (!oamr_co_node_id_valid(cfg->node_id) || !oamr_co_node_id_valid(cfg->base_node_id) || cfg->node_id == cfg->base_node_id ||
        cfg->permit_cob_id < 0x081u || cfg->permit_cob_id > 0x57Fu || cfg->permit_period_us == 0u || cfg->hb_consumer_timeout_us == 0u ||
        cfg->hb_producer_period_us == 0u || cfg->status_timeout_us == 0u || cfg->nmt_retry_us == 0u || cfg->tpdo1_resync_frames == 0u ||
        (cfg->send == NULL && cfg->send_class == NULL) || (cfg->send_class != NULL && cfg->tx_status == NULL)) {
        return false;
    }
    hb.node_id = cfg->node_id;
    hb.timeout_us = cfg->hb_consumer_timeout_us;
    if (oamr_co_hb_init(&l->hb, &hb, now_us) == OAMR_CO_HB_NOT_CONFIGURED) {
        return false;
    }
    l->next_permit_us = now_us;
    l->next_hb_us = now_us;
    l->configured = true;
    return true;
}

static bool send_frame(oamr_lift_link_t *l, uint32_t id, const uint8_t *data, uint8_t dlc, oamr_lift_tx_class_t cls, uint64_t now_us, uint32_t *token)
{
    oamr_co_frame_t f;

    memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = dlc;
    memcpy(f.data, data, dlc);
    if (l->cfg.send_class != NULL) {
        return l->cfg.send_class(l->cfg.send_ctx, &f, cls, now_us, token);
    }
    if (token != NULL) {
        *token = 0u;
    }
    return l->cfg.send(l->cfg.send_ctx, &f);
}

static void status_reset(oamr_lift_link_t *l)
{
    l->status_seen = false;
    l->counter_seen = false;
    l->in_sync = false;
    l->run = 0u;
}

static void on_tpdo1(oamr_lift_link_t *l, const oamr_co_frame_t *f, uint64_t rx_us)
{
    uint8_t counter = f->data[7];

    l->tpdo1_frames++;
    l->status.state = f->data[0];
    l->status.flags = f->data[1];
    l->status.position = oamr_co_get_le16(&f->data[2]);
    l->status.active_stop_id = f->data[4];
    l->status.last_seq = f->data[5];
    l->status.cmd_result = f->data[6];
    l->status.status_counter = counter;
    l->status_seen = true;
    l->status_rx_us = rx_us;
    if (!l->counter_seen) {
        l->counter_seen = true;
        l->run = 1u;
        l->in_sync = false;
    } else {
        uint8_t gap = (uint8_t)(counter - l->last_counter - 1u); /* frames missed; a repeated counter is 255 */

        if (gap == 0u) {
            if (l->run < 255u) {
                l->run++;
            }
        } else {
            l->tpdo1_gaps++;
            if (gap > l->cfg.tpdo1_gap_limit) {
                if (l->in_sync) {
                    l->tpdo1_losses++;
                }
                l->in_sync = false;
                l->run = 1u;
            } else if (!l->in_sync) {
                l->run = 1u;
            }
        }
    }
    l->last_counter = counter;
    if (!l->in_sync && l->run >= l->cfg.tpdo1_resync_frames) {
        l->in_sync = true;
    }
}

void oamr_lift_link_on_frame(oamr_lift_link_t *l, const oamr_co_frame_t *f, uint64_t rx_us)
{
    oamr_co_nmt_state_t state;
    oamr_co_emcy_t emcy;
    uint8_t node;

    if (!l->configured || f == NULL || f->extended || f->dlc > 8u) {
        return;
    }
    node = l->cfg.node_id;
    if (oamr_co_decode_heartbeat(f, node, &state) == OAMR_CO_DEC_OK) {
        (void)oamr_co_hb_on_frame(&l->hb, f, rx_us);
        l->hb_frames++;
        if (state != OAMR_CO_NMT_OPERATIONAL) {
            status_reset(l); /* the node restarted or left operational: its status counter starts again */
        }
        return;
    }
    if (f->id == (OAMR_LIFT_COB_HEARTBEAT_BASE + node)) {
        (void)oamr_co_hb_on_frame(&l->hb, f, rx_us); /* counted as malformed by the consumer; it does not refresh it */
        l->malformed++;
        return;
    }
    if (f->id == (OAMR_LIFT_COB_TPDO1_BASE + node)) {
        if (f->dlc != 8u) {
            l->malformed++;
        } else {
            on_tpdo1(l, f, rx_us);
        }
        return;
    }
    if (f->id == (OAMR_LIFT_COB_TPDO2_BASE + node)) {
        l->tpdo2_frames++;
        return;
    }
    if (f->id == (OAMR_LIFT_COB_EMCY_BASE + node)) {
        if (oamr_co_decode_emcy(f, node, &emcy) == OAMR_CO_DEC_OK) {
            l->emcy_frames++;
            l->last_emcy_code = emcy.error_code;
        } else {
            l->malformed++;
        }
        return;
    }
    l->unexpected++;
}

void oamr_lift_link_set_permit(oamr_lift_link_t *l, bool permit, oamr_lift_reason_t reason)
{
    if (l->flag && !permit) {
        l->deny_pending = true; /* latched: the deny and its reason are what the next accepted frame says, whatever the flag becomes before that */
        l->deny_reason = (reason == OAMR_LIFT_REASON_NONE) ? (uint8_t)OAMR_LIFT_REASON_UNKNOWN : (uint8_t)reason;
        l->withdrawals++;
    } else if (!l->flag && permit) {
        l->grants++;
    }
    l->flag = permit;
    l->reason = (uint8_t)reason;
}

bool oamr_lift_link_alive(oamr_lift_link_t *l, uint64_t now_us)
{
    if (!l->configured || oamr_co_hb_classify(&l->hb, now_us) != OAMR_CO_HB_ALIVE) {
        return false;
    }
    if (l->hb.last_state != OAMR_CO_NMT_OPERATIONAL) {
        return false;
    }
    return l->status_seen && l->in_sync && now_us >= l->status_rx_us && (now_us - l->status_rx_us) <= l->cfg.status_timeout_us;
}

/*
 * One permit frame. withdraw = the latched deny is delivered: the payload is the DENY with its latched reason, NOT the live flag (the live flag may have
 * been set again by evidence that recovered while the controller refused the frame). Otherwise the payload is the live decision; a denial never carries the
 * reason 0.
 */
static void send_permit(oamr_lift_link_t *l, uint64_t now_us, bool withdraw)
{
    uint8_t data[OAMR_LIFT_PERMIT_LEN];
    uint16_t next = (uint16_t)(l->seq + 1u);
    bool flag = withdraw ? false : l->flag;
    uint8_t reason = withdraw ? l->deny_reason : l->reason;
    uint32_t token = 0u;

    if (!flag && reason == (uint8_t)OAMR_LIFT_REASON_NONE) {
        reason = (uint8_t)OAMR_LIFT_REASON_UNKNOWN;
    }
    oamr_lift_permit_encode(data, flag, l->cfg.boot_id, next, (oamr_lift_reason_t)reason);
    if (!send_frame(l, l->cfg.permit_cob_id, data, (uint8_t)OAMR_LIFT_PERMIT_LEN, flag ? OAMR_LIFT_TX_GRANT : OAMR_LIFT_TX_DENY, now_us, &token)) {
        l->permit_tx_failed++;
        return; /* the sequence is not used up: the next call sends this one again */
    }
    l->seq = next;
    l->permit_frames++;
    if (withdraw) {
        l->permit_withdraw_frames++; /* counted only here: a frame whose payload is the deny, accepted by the controller */
        l->deny_pending = false;
        if (l->cfg.send_class != NULL) {
            l->deny_tokens[l->deny_n++] = token; /* booked: delivered only when the controller reports its transmission (oamr_lift_link_poll); a place is free (checked by the caller) */
            l->deny_newest = token;
            l->deny_inflight = true;
        } else {
            l->permit_withdraw_transmitted++; /* no delivery report on this interface: acceptance is taken for transmission */
        }
        l->next_permit_us = now_us + l->cfg.permit_period_us;
    } else {
        l->next_permit_us += l->cfg.permit_period_us;
        if (l->next_permit_us <= now_us) {
            l->next_permit_us = now_us + l->cfg.permit_period_us;
        }
    }
}

void oamr_lift_link_poll(oamr_lift_link_t *l, uint64_t now_us)
{
    if (!l->configured) {
        return;
    }
    (void)oamr_co_hb_classify(&l->hb, now_us);

    /* Heartbeat producer, one byte (OD section 2): the boot-up message, then the NMT state operational. */
    if (!l->bootup_sent || now_us >= l->next_hb_us) {
        uint8_t state = l->bootup_sent ? (uint8_t)OAMR_LIFT_NMT_STATE_OPERATIONAL : 0u;

        if (send_frame(l, OAMR_LIFT_COB_HEARTBEAT_BASE + l->cfg.base_node_id, &state, 1u, OAMR_LIFT_TX_OTHER, now_us, NULL)) {
            l->bootup_sent = true;
            l->next_hb_us = now_us + l->cfg.hb_producer_period_us;
        }
    }

    /* NMT start of CTL-017 when its heartbeat (alive) says it is not operational. */
    if (oamr_co_hb_classify(&l->hb, now_us) == OAMR_CO_HB_ALIVE && l->hb.last_state != OAMR_CO_NMT_OPERATIONAL &&
        (!l->nmt_sent_once || (now_us - l->last_nmt_us) >= l->cfg.nmt_retry_us)) {
        uint8_t data[2];

        data[0] = (uint8_t)OAMR_CO_NMT_CMD_START;
        data[1] = l->cfg.node_id;
        if (send_frame(l, OAMR_LIFT_COB_NMT, data, 2u, OAMR_LIFT_TX_OTHER, now_us, NULL)) {
            l->nmt_sent_once = true;
            l->last_nmt_us = now_us;
            l->nmt_starts++;
        }
    }

    /* The ledger of the accepted denies (independent firmware audit, 19 Dec round-4 spot-check, H3 deny accounting): what became of EACH of them? Transmitted = delivered;
     * cancelled, flushed or unknown = lost. A deny that is lost and is the LATEST one (the one with the latest denial reason) is sent again; one that is lost while a later
     * deny exists is covered by that later one. Every accepted deny leaves the ledger exactly once, as transmitted or as lost. */
    if (l->deny_n != 0u) {
        uint8_t i = 0u;
        bool newest_lost = false;

        while (i < l->deny_n) {
            const oamr_lift_tx_status_t st = l->cfg.tx_status(l->cfg.send_ctx, l->deny_tokens[i], now_us);

            if (st == OAMR_LIFT_TX_PENDING) {
                i++;
                continue;
            }
            if (st == OAMR_LIFT_TX_TRANSMITTED) {
                l->permit_withdraw_transmitted++;
            } else {
                l->permit_withdraw_lost++;
                newest_lost = newest_lost || (l->deny_tokens[i] == l->deny_newest);
            }
            memmove(&l->deny_tokens[i], &l->deny_tokens[i + 1u], (size_t)(l->deny_n - i - 1u) * sizeof(l->deny_tokens[0]));
            l->deny_n--;
        }
        l->deny_inflight = (l->deny_n != 0u);
        if (newest_lost && !l->deny_pending) {
            l->deny_pending = true;
            l->deny_retry_us = now_us + (l->cfg.permit_period_us / 5u);
        }
    }

    /* The permit frame: the latched deny first and at once; while its transmission is not known no other permit frame goes out (a grant least of all); then periodic by
     * the live flag. */
    if (l->deny_pending) {
        if (l->deny_n >= OAMR_LIFT_DENY_TRACKED) {
            l->permit_deny_held++; /* every place of the ledger is taken: the latched deny waits until the fate of one of them is known (none is forgotten) */
        } else if (now_us >= l->deny_retry_us) {
            send_permit(l, now_us, true);
        }
    } else if (l->deny_inflight) {
        if (l->flag && now_us >= l->next_permit_us) {
            l->permit_grants_withheld++;
        }
    } else if (now_us >= l->next_permit_us) {
        send_permit(l, now_us, false);
    }
}

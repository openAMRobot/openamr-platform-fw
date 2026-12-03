/* SPDX-License-Identifier: MIT */
/* LANE H DRAFT, needs two human approvals, one of them Evans. See lift_link.h. */
#include "oamr/lift_link.h"

#include <string.h>

bool oamr_lift_link_init(oamr_lift_link_t *l, const oamr_lift_link_cfg_t *cfg, oamr_co_send_fn send,
                         void *send_ctx)
{
    (void)memset(l, 0, sizeof(*l));
    if (cfg != NULL) {
        l->cfg = *cfg;
    }
    l->send = send;
    l->send_ctx = send_ctx;
    l->configured = send != NULL && l->cfg.keepalive_us != 0u && l->cfg.status_stale_us != 0u &&
                    l->cfg.n_stops != 0u;
    return l->configured;
}

static bool tx(oamr_lift_link_t *l, uint8_t op, uint8_t stop_id, bool new_seq, uint64_t now_us)
{
    oamr_co_frame_t f;
    if (l->send == NULL) {
        return false;
    }
    if (new_seq) {
        l->seq = (uint8_t)(l->seq + 1u);
    }
    (void)memset(&f, 0, sizeof(f));
    f.id = OAMR_LIFT_RPDO1;
    f.dlc = 3u;
    f.data[0] = l->seq;
    f.data[1] = op;
    f.data[2] = stop_id;
    if (!l->send(l->send_ctx, &f)) {
        l->tx_failures += 1u;
        return false;
    }
    l->sent += 1u;
    l->last_tx_us = now_us;
    return true;
}

bool oamr_lift_link_on_frame(oamr_lift_link_t *l, const oamr_co_frame_t *f, uint64_t now_us)
{
    if (f == NULL || f->extended || f->id != OAMR_LIFT_TPDO1) {
        return false;
    }
    if (f->dlc != 8u || f->data[0] > OAMR_LIFT_ST_FAULT) {
        l->bad_frames += 1u;
        return true;
    }
    l->have_status = true;
    l->status_us = now_us;
    l->state = f->data[0];
    l->flags = f->data[1];
    l->position_raw = (uint16_t)(f->data[2] | ((uint16_t)f->data[3] << 8));
    l->last_seq_echo = f->data[5];
    l->cmd_result = f->data[6];
    return true;
}

static oamr_lift_result_t start(oamr_lift_link_t *l, uint8_t op, uint8_t stop_id, bool permit, uint64_t now_us)
{
    if (!l->configured) {
        l->rejected += 1u;
        return OAMR_LIFT_REJ_CONFIG;
    }
    if (!permit) {
        l->rejected += 1u;
        return OAMR_LIFT_REJ_PERMIT;
    }
    if (!tx(l, op, stop_id, true, now_us)) {
        l->active = false;
        return OAMR_LIFT_REJ_TX;
    }
    l->active = true;
    l->cmd_us = now_us;
    l->active_op = op;
    l->active_stop = stop_id;
    l->permit_prev = true;
    return OAMR_LIFT_OK;
}

oamr_lift_result_t oamr_lift_link_move(oamr_lift_link_t *l, uint8_t stop_id, bool permit, uint64_t now_us)
{
    if (stop_id >= l->cfg.n_stops) {
        l->rejected += 1u;
        return OAMR_LIFT_REJ_ARG;
    }
    return start(l, OAMR_LIFT_OP_MOVE_TO_STOP, stop_id, permit, now_us);
}

oamr_lift_result_t oamr_lift_link_home(oamr_lift_link_t *l, bool permit, uint64_t now_us)
{
    return start(l, OAMR_LIFT_OP_START_HOMING, 0u, permit, now_us);
}

oamr_lift_result_t oamr_lift_link_stop(oamr_lift_link_t *l, uint64_t now_us)
{
    l->active = false; /* the keep-alive ends whatever the transmit result */
    if (!tx(l, OAMR_LIFT_OP_STOP, 0u, true, now_us)) {
        return OAMR_LIFT_REJ_TX;
    }
    l->stops_sent += 1u;
    return OAMR_LIFT_OK;
}

oamr_lift_result_t oamr_lift_link_clear_fault(oamr_lift_link_t *l, bool base_stopped, uint64_t now_us)
{
    if (!l->configured) {
        l->rejected += 1u;
        return OAMR_LIFT_REJ_CONFIG;
    }
    if (!base_stopped) {
        l->rejected += 1u;
        return OAMR_LIFT_REJ_NOT_STOPPED;
    }
    return tx(l, OAMR_LIFT_OP_CLEAR_FAULT, 0u, true, now_us) ? OAMR_LIFT_OK : OAMR_LIFT_REJ_TX;
}

void oamr_lift_link_tick(oamr_lift_link_t *l, bool permit, bool stop_request, uint64_t now_us)
{
    if (l->active && (!permit || stop_request)) {
        (void)oamr_lift_link_stop(l, now_us);
    } else if (l->active) {
        bool done = l->have_status && l->status_us > l->cmd_us && l->last_seq_echo == l->seq &&
                    (l->state == OAMR_LIFT_ST_IDLE || l->state == OAMR_LIFT_ST_FAULT ||
                     l->state == OAMR_LIFT_ST_UNHOMED);
        if (done) {
            l->active = false;
        } else if (now_us - l->last_tx_us >= l->cfg.keepalive_us) {
            /* Same sequence: a repeat is a keep-alive, not a new command. */
            (void)tx(l, l->active_op, l->active_stop, false, now_us);
        }
    }
    l->permit_prev = permit;
}

bool oamr_lift_link_known(const oamr_lift_link_t *l, uint64_t now_us)
{
    return l->have_status && now_us >= l->status_us && now_us - l->status_us <= l->cfg.status_stale_us;
}

bool oamr_lift_link_moving(const oamr_lift_link_t *l)
{
    return l->state == OAMR_LIFT_ST_MOVING || l->state == OAMR_LIFT_ST_HOMING ||
           l->state == OAMR_LIFT_ST_STOPPING;
}

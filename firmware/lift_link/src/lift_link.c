/* SPDX-License-Identifier: MIT */
#include "oamr/lift_link.h"

#include <string.h>

static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8u));
}

bool oamr_lift_link_config_valid(const oamr_lift_link_config_t *config)
{
    return (config != NULL) && (config->heartbeat_timeout_ms != 0u) &&
           (config->heartbeat_timeout_ms <= 10000u) && (config->counter_gap_limit != 0u) &&
           (config->counter_resync_frames != 0u);
}

bool oamr_lift_link_init(oamr_lift_link_t *link, const oamr_lift_link_config_t *config)
{
    if (link == NULL) {
        return false;
    }
    (void)memset(link, 0, sizeof(*link));
    link->link = OAMR_LIFT_LINK_UNKNOWN;
    if (!oamr_lift_link_config_valid(config)) {
        return false;
    }
    link->config = *config;
    link->configured = true;
    return true;
}

bool oamr_lift_decode_status(const uint8_t *data, uint8_t dlc, oamr_lift_status_t *out)
{
    if ((data == NULL) || (out == NULL) || (dlc != 8u)) {
        return false;
    }
    if (data[0] > (uint8_t)OAMR_LIFT_STATE_FAULT) {
        return false;
    }
    if ((data[4] > 2u) && (data[4] != OAMR_LIFT_STOP_NONE)) {
        return false;
    }
    out->state = data[0];
    out->flags = data[1];
    out->position_raw = rd_u16(&data[2]);
    out->active_stop_id = data[4];
    out->last_seq = data[5];
    out->cmd_result = data[6];
    out->status_counter = data[7];
    return true;
}

bool oamr_lift_decode_status2(const uint8_t *data, uint8_t dlc, oamr_lift_status2_t *out)
{
    if ((data == NULL) || (out == NULL) || (dlc != 8u)) {
        return false;
    }
    if ((data[1] > 2u) && (data[1] != OAMR_LIFT_STOP_NONE)) {
        return false;
    }
    if ((data[7] & 0xF8u) != 0u) {
        return false;
    }
    out->inputs = data[0];
    out->target_stop_id = data[1];
    out->motor_current_ma = rd_u16(&data[2]);
    out->velocity_raw = (int16_t)rd_u16(&data[4]);
    out->faults_f01_f08 = data[6];
    out->aux_flags = data[7];
    return true;
}

bool oamr_lift_decode_emcy(const uint8_t *data, uint8_t dlc, oamr_lift_emcy_t *out)
{
    if ((data == NULL) || (out == NULL) || (dlc != 8u)) {
        return false;
    }
    out->code = rd_u16(&data[0]);
    out->error_register = data[2];
    (void)memcpy(out->vendor, &data[3], sizeof(out->vendor));
    return true;
}

static bool nmt_state_valid(uint8_t s)
{
    return (s == OAMR_LIFT_NMT_BOOTUP) || (s == OAMR_LIFT_NMT_STOPPED) ||
           (s == OAMR_LIFT_NMT_OPERATIONAL) || (s == OAMR_LIFT_NMT_PREOPERATIONAL);
}

static void handle_status(oamr_lift_link_t *link, const oamr_lift_status_t *st, uint64_t now_us)
{
    if (link->status_valid) {
        uint8_t step = (uint8_t)(st->status_counter - link->status.status_counter);
        if ((step == 0u) || (step > link->config.counter_gap_limit)) {
            link->counters.counter_gaps++;
            link->counter_in_sync = false;
            link->resync_left = link->config.counter_resync_frames;
        } else if (!link->counter_in_sync) {
            if (link->resync_left > 0u) {
                link->resync_left--;
            }
            if (link->resync_left == 0u) {
                link->counter_in_sync = true;
            }
        } else {
            /* in sync, nothing to do */
        }
    } else {
        link->counter_in_sync = true;
    }
    link->status = *st;
    link->status_us = now_us;
    link->status_valid = true;
}

oamr_lift_rx_t oamr_lift_link_rx(oamr_lift_link_t *link, const oamr_can_frame_t *frame,
                                 uint64_t now_us)
{
    if ((link == NULL) || (frame == NULL) || (frame->id_type != OAMR_CAN_ID_STANDARD) ||
        (frame->error_flags != OAMR_CAN_ERROR_NONE)) {
        return OAMR_LIFT_RX_FOREIGN;
    }
    if (!link->configured) {
        return OAMR_LIFT_RX_FOREIGN;
    }
    switch (frame->id) {
    case OAMR_LIFT_COB_TPDO1: {
        oamr_lift_status_t st;
        if (!oamr_lift_decode_status(frame->data, frame->dlc, &st)) {
            break;
        }
        link->counters.status_frames++;
        handle_status(link, &st, now_us);
        return OAMR_LIFT_RX_STATUS;
    }
    case OAMR_LIFT_COB_TPDO2: {
        oamr_lift_status2_t st2;
        if (!oamr_lift_decode_status2(frame->data, frame->dlc, &st2)) {
            break;
        }
        link->counters.status2_frames++;
        link->status2 = st2;
        link->status2_us = now_us;
        link->status2_valid = true;
        return OAMR_LIFT_RX_STATUS2;
    }
    case OAMR_LIFT_COB_EMCY: {
        oamr_lift_emcy_t em;
        if (!oamr_lift_decode_emcy(frame->data, frame->dlc, &em)) {
            break;
        }
        link->counters.emcy_frames++;
        link->last_emcy = em;
        link->emcy_seen = true;
        return OAMR_LIFT_RX_EMCY;
    }
    case OAMR_LIFT_COB_HEARTBEAT:
        /* Exactly one byte with a valid NMT state; anything else does not
         * refresh the supervision (same rule as the node's own consumer). */
        if ((frame->dlc != 1u) || !nmt_state_valid(frame->data[0])) {
            break;
        }
        link->counters.heartbeat_frames++;
        if (frame->data[0] == OAMR_LIFT_NMT_BOOTUP) {
            link->counters.bootups++;
            /* Node restarted: its status counter restarts at 0. */
            link->status_valid = false;
            link->status2_valid = false;
            link->counter_in_sync = false;
        }
        if ((frame->data[0] == OAMR_LIFT_NMT_BOOTUP) ||
            ((frame->data[0] == OAMR_LIFT_NMT_PREOPERATIONAL) &&
             ((link->link != OAMR_LIFT_LINK_OK) ||
              (link->nmt_state != OAMR_LIFT_NMT_PREOPERATIONAL)))) {
            /* Boot-up or a (new) entry into PRE-OPERATIONAL: allow a fresh
             * bounded series of starts. Repeated PRE-OPERATIONAL heartbeats
             * do not re-arm it. */
            link->nmt_start.armed = true;
            link->nmt_start.tries = 0u;
        } else if (frame->data[0] != OAMR_LIFT_NMT_PREOPERATIONAL) {
            link->nmt_start.armed = false;
        }
        link->nmt_state = frame->data[0];
        link->last_heartbeat_us = now_us;
        link->link = OAMR_LIFT_LINK_OK;
        return OAMR_LIFT_RX_HEARTBEAT;
    default:
        return OAMR_LIFT_RX_FOREIGN;
    }
    link->counters.malformed_frames++;
    return OAMR_LIFT_RX_MALFORMED;
}

void oamr_lift_link_poll(oamr_lift_link_t *link, uint64_t now_us)
{
    if ((link == NULL) || !link->configured || (link->link != OAMR_LIFT_LINK_OK)) {
        return;
    }
    if ((now_us >= link->last_heartbeat_us) &&
        ((now_us - link->last_heartbeat_us) >
         ((uint64_t)link->config.heartbeat_timeout_ms * 1000u))) {
        link->link = OAMR_LIFT_LINK_LOST;
        link->counters.heartbeat_losses++;
        link->nmt_start.armed = false;
        link->status_valid = false;
        link->status2_valid = false;
        link->counter_in_sync = false;
    }
}

bool oamr_lift_link_status_usable(const oamr_lift_link_t *link)
{
    return (link != NULL) && link->configured && (link->link == OAMR_LIFT_LINK_OK) &&
           link->status_valid && link->counter_in_sync;
}

void oamr_lift_link_enable_nmt_start(oamr_lift_link_t *link, bool enabled)
{
    if (link != NULL) {
        link->nmt_start.enabled = enabled;
    }
}

bool oamr_lift_link_nmt_start_due(oamr_lift_link_t *link, uint64_t now_us,
                                  oamr_can_frame_t *out)
{
    oamr_lift_nmt_start_t *st;

    if ((link == NULL) || (out == NULL) || !link->configured) {
        return false;
    }
    st = &link->nmt_start;
    if (!st->enabled || !st->armed || (link->link != OAMR_LIFT_LINK_OK) ||
        ((link->nmt_state != OAMR_LIFT_NMT_BOOTUP) &&
         (link->nmt_state != OAMR_LIFT_NMT_PREOPERATIONAL)) ||
        (st->tries >= OAMR_LIFT_NMT_START_MAX_TRIES)) {
        return false;
    }
    if ((st->tries > 0u) && ((now_us < st->last_try_us) ||
                             ((now_us - st->last_try_us) < OAMR_LIFT_NMT_START_RETRY_US))) {
        return false;
    }
    st->tries++;
    st->last_try_us = now_us;
    st->starts_sent++;
    oamr_lift_encode_nmt_start(out);
    return true;
}

static void frame_init(oamr_can_frame_t *out, uint32_t id, uint8_t dlc)
{
    (void)memset(out, 0, sizeof(*out));
    out->id = id;
    out->id_type = OAMR_CAN_ID_STANDARD;
    out->error_flags = OAMR_CAN_ERROR_NONE;
    out->dlc = dlc;
}

bool oamr_lift_encode_command(uint8_t seq, oamr_lift_op_t op, uint8_t stop_id,
                              oamr_can_frame_t *out)
{
    if ((out == NULL) || ((unsigned)op > (unsigned)OAMR_LIFT_OP_START_HOMING)) {
        return false;
    }
    if ((op == OAMR_LIFT_OP_MOVE_TO_STOP) && (stop_id > 2u)) {
        return false;
    }
    frame_init(out, OAMR_LIFT_COB_RPDO1, 3u);
    out->data[0] = seq;
    out->data[1] = (uint8_t)op;
    out->data[2] = stop_id;
    return true;
}

bool oamr_lift_encode_aux(bool head_light_on, uint8_t dim_percent, bool getac_enable,
                          oamr_can_frame_t *out)
{
    if ((out == NULL) || (dim_percent > 100u)) {
        return false;
    }
    frame_init(out, OAMR_LIFT_COB_RPDO2, 3u);
    out->data[0] = head_light_on ? 1u : 0u;
    out->data[1] = dim_percent;
    out->data[2] = getac_enable ? 1u : 0u;
    return true;
}

void oamr_lift_encode_nmt_start(oamr_can_frame_t *out)
{
    if (out == NULL) {
        return;
    }
    frame_init(out, OAMR_LIFT_COB_NMT, 2u);
    out->data[0] = OAMR_LIFT_NMT_CMD_START;
    out->data[1] = OAMR_LIFT_NODE_ID;
}

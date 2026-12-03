/* SPDX-License-Identifier: MIT */
/* LANE H DRAFT, needs two human approvals, one of them Evans. Not to be
 * flashed before approval. See oamr/base_safety.h. */
#include "oamr/base_safety.h"

#include "oamr/co_cobid.h"
#include "oamr/co_sdo_download.h"

#include <math.h>
#include <string.h>

/* CiA 402 controlword values (CiA 402 state machine; ZLAC routine V1.07). */
#define CW_DISABLE_VOLTAGE 0x0000u
#define CW_SHUTDOWN 0x0006u
#define CW_SWITCH_ON 0x0007u
#define CW_ENABLE_OPERATION 0x000Fu
#define CW_FAULT_RESET 0x0080u
/* Statusword decoding as oamr_402_state_from_statusword (zlac_telemetry.h);
 * repeated here so firmware/safety does not depend on the ZLAC backend. */
#define ST_UNKNOWN 0u
#define ST_SWITCH_ON_DISABLED 2u
#define ST_READY 3u
#define ST_SWITCHED_ON 4u
#define ST_OPERATION_ENABLED 5u
#define ST_FAULT 8u

/* Parameter writes of the PREPARE phase, in order. */
enum { PW_LINK_LOSS = 0, PW_HEARTBEAT, PW_SAVE, PW_NMT, PW_DONE };

void oamr_base_safety_default_config(oamr_base_safety_cfg_t *cfg)
{
    (void)memset(cfg, 0, sizeof(*cfg));
    cfg->drive_node_id = 1u;           /* rc.2 fact H2 */
    cfg->debounce_us = 20000u;         /* rev 5 5.2 */
    cfg->qualify_window_us = 1000000u; /* rev 5 5.2 */
    cfg->qualify_hold_us = 20000u;     /* rev 5 5.2 */
    cfg->reset_invalid_us = 2000000u;  /* rev 5 5.1 */
    cfg->reset_hold_us = 5000000u;     /* rev 5 T8 */
}

void oamr_base_safety_proposed_config(oamr_base_safety_cfg_t *cfg)
{
    oamr_base_safety_default_config(cfg);
    cfg->cmd_timeout_us = 200000u;        /* PROPOSED, TODO(Evans) */
    cfg->host_timeout_us = 500000u;       /* PROPOSED, TODO(Evans) */
    cfg->estop_diag_timeout_us = 500000u; /* PROPOSED, TODO(Evans) */
    cfg->drive_timeout_us = 300000u;      /* PROPOSED */
    cfg->nmt_start_drive = true;          /* PROPOSED */
    cfg->link_loss_ms = 250u;             /* PROPOSED, 2000h */
    cfg->heartbeat_ms = 100u;             /* PROPOSED, 1017h */
    cfg->sdo_timeout_us = 50000u;         /* PROPOSED */
    cfg->cw_repeat_us = 50000u;           /* PROPOSED */
    cfg->stop_wheel_rad_s = 0.1f;         /* PROPOSED: 0.01 m/s at 0.1 m wheel radius, TODO(Evans) */
    cfg->stop_hold_us = 500000u;          /* PROPOSED #20 */
    cfg->lift_blocks_base = true;         /* PROPOSED P-03 interlock */
}

static bool cfg_valid(const oamr_base_safety_cfg_t *c)
{
    if (c->drive_node_id < 1u || c->drive_node_id > 127u || c->debounce_us == 0u ||
        c->qualify_window_us == 0u || c->reset_invalid_us == 0u) {
        return false;
    }
    if (c->motion_enable &&
        (c->cmd_timeout_us == 0u || c->host_timeout_us == 0u || c->estop_diag_timeout_us == 0u ||
         c->drive_timeout_us == 0u || c->sdo_timeout_us == 0u || c->cw_repeat_us == 0u ||
         !(c->stop_wheel_rad_s > 0.0f) || !isfinite(c->stop_wheel_rad_s))) {
        return false; /* motion needs every ruling; unknown denies */
    }
    return true;
}

static void raise(oamr_base_safety_t *s, oamr_sm_event_t ev, uint8_t param, bool queued)
{
    if (s->evq_n >= OAMR_BS_EVQ) {
        s->evq_overflow += 1u;
        /* Overflow fails safe: the last slot becomes a drive fault report
         * which locks the machine (rows D1/D2). */
        s->evq[OAMR_BS_EVQ - 1u] = (oamr_sm_event_in_t){OAMR_SM_EV_DRIVE_FAULT, false, false, false, 0u};
        return;
    }
    s->evq[s->evq_n++] = (oamr_sm_event_in_t){ev, false, false, queued, param};
}

bool oamr_base_safety_init(oamr_base_safety_t *s, const oamr_base_safety_cfg_t *cfg, oamr_co_send_fn send,
                           void *send_ctx, bool (*sdo_channel_free)(void *), void (*sdo_hold)(void *, bool),
                           void *sdo_ctx, uint8_t boot_cause)
{
    oamr_sm_config_t smc;
    (void)memset(s, 0, sizeof(*s));
    if (cfg == NULL) {
        oamr_base_safety_default_config(&s->cfg);
    } else {
        s->cfg = *cfg;
    }
    smc.c3_wcm_blocks_run = s->cfg.c3_wcm_blocks_run;
    oamr_sm_init(&s->sm, &smc);
    s->send = send;
    s->send_ctx = send_ctx;
    s->sdo_channel_free = sdo_channel_free;
    s->sdo_hold = sdo_hold;
    s->sdo_ctx = sdo_ctx;
    s->configured = cfg_valid(&s->cfg);
    if (s->cfg.motion_enable && (send == NULL || sdo_channel_free == NULL || sdo_hold == NULL)) {
        s->configured = false;
    }
    s->last_state = OAMR_SM_LOCKED;
    s->request = OAMR_DRIVE_REQ_DISABLED;
    raise(s, OAMR_SM_EV_BOOT, boot_cause <= OAMR_SM_CAUSE_SOFTWARE ? boot_cause : OAMR_SM_CAUSE_SOFTWARE,
          false);
    return s->configured;
}

/* ---- Hooks ------------------------------------------------------------ */

static oamr_drive_permit_t hook_permit(void *ctx, const oamr_drive_safety_view_t *view)
{
    oamr_base_safety_t *s = (oamr_base_safety_t *)ctx;
    s->view = *view;
    s->view_valid = true;
    bool ok = s->configured && s->cfg.motion_enable && s->sm.state == OAMR_SM_RUN &&
              s->sm.motor == OAMR_SM_MOTOR_FOLLOW && view->inhibit == 0u && view->readback_all_match &&
              view->heartbeat_alive && !view->bus_off && view->statusword_valid &&
              (view->statusword & 0x0008u) == 0u && view->left_feedback_valid && view->right_feedback_valid &&
              view->cia402_state == ST_OPERATION_ENABLED && s->cia == OAMR_BS_CIA_ENABLED;
    if (ok && s->cfg.lift_blocks_base && (!s->in.lift_known || s->in.lift_moving)) {
        ok = false;
    }
    if (ok) {
        s->granted += 1u;
        return OAMR_DRIVE_PERMIT_GRANTED;
    }
    s->denied += 1u;
    return OAMR_DRIVE_PERMIT_DENIED;
}

static bool hook_command_fresh(void *ctx, uint64_t command_us, uint64_t now_us)
{
    oamr_base_safety_t *s = (oamr_base_safety_t *)ctx;
    if (command_us == 0u || now_us < command_us || s->cfg.cmd_timeout_us == 0u) {
        return false;
    }
    if (command_us != s->cmd_us) {
        /* A new command: motion_cmd of the state machine. Queued when it
         * was stamped before the latest RUN entry (rev 5 T2, rows X*). */
        s->cmd_us = command_us;
        raise(s, OAMR_SM_EV_MOTION_CMD, 0u, command_us < s->run_entry_us);
    }
    bool cmd_fresh = (now_us - command_us) <= s->cfg.cmd_timeout_us;
    if (s->cmd_was_fresh && !cmd_fresh) {
        s->cmd_stale_pending = true; /* applied in RUN only (not_applicable list) */
    }
    s->cmd_was_fresh = cmd_fresh;
    return cmd_fresh;
}

static void hook_report_fault(void *ctx, const oamr_drive_fault_report_t *r)
{
    oamr_base_safety_t *s = (oamr_base_safety_t *)ctx;
    s->faults_seen += 1u;
    switch (r->kind) {
    case OAMR_DRIVE_FAULT_EMCY:
    case OAMR_DRIVE_FAULT_STATUSWORD:
        raise(s, OAMR_SM_EV_DRIVE_FAULT, 0u, false);
        break;
    case OAMR_DRIVE_FAULT_READBACK:
        raise(s, OAMR_SM_EV_DRIVE_COMMS, OAMR_SM_DRIVE_CONFIG, false);
        break;
    case OAMR_DRIVE_FAULT_DRIVE_RESTART:
        s->param_step = PW_LINK_LOSS; /* drive lost its volatile writes: redo */
        s->param_failed = false;
        s->cia = OAMR_BS_CIA_IDLE;
        raise(s, OAMR_SM_EV_DRIVE_COMMS, OAMR_SM_DRIVE_COMMS, false);
        break;
    case OAMR_DRIVE_FAULT_BUS_RECOVERED:
        break; /* recovery is not permission; run_ok decides */
    default:   /* heartbeat lost, bus-off, feedback lost, unknown kinds */
        raise(s, OAMR_SM_EV_DRIVE_COMMS, OAMR_SM_DRIVE_COMMS, false);
        break;
    }
}

static void hook_request_state(void *ctx, oamr_drive_state_request_t request)
{
    oamr_base_safety_t *s = (oamr_base_safety_t *)ctx;
    s->request = request;
}

const oamr_drive_safety_hooks_t *oamr_base_safety_hooks(oamr_base_safety_t *s,
                                                        oamr_drive_safety_hooks_t *storage)
{
    if (s == NULL || storage == NULL || !s->configured || !s->cfg.motion_enable) {
        return NULL; /* no provider: the drive path stays exactly PR 1 */
    }
    storage->ctx = s;
    storage->permit = hook_permit;
    storage->command_fresh = hook_command_fresh;
    storage->report_fault = hook_report_fault;
    storage->request_state = hook_request_state;
    return storage;
}

/* ---- Host side ----------------------------------------------------------- */

void oamr_base_safety_host_session(oamr_base_safety_t *s, uint32_t session, uint64_t now_us)
{
    if (session == 0u) {
        return;
    }
    s->session = session;
    s->last_seq = 0u;
    s->host_us = now_us;
    s->host_alive = true;
}

void oamr_base_safety_host_heartbeat(oamr_base_safety_t *s, uint32_t session, uint64_t now_us)
{
    if (session != 0u && session == s->session) {
        s->host_us = now_us;
        s->host_alive = true;
    }
}

void oamr_base_safety_host_event(oamr_base_safety_t *s, oamr_sm_event_t ev, uint32_t session, uint32_t seq)
{
    if (s->evq_n >= OAMR_BS_EVQ) {
        s->evq_overflow += 1u;
        return;
    }
    bool old = session == 0u || session != s->session;
    bool replay = !old && seq <= s->last_seq;
    if (!old && !replay) {
        s->last_seq = seq;
    }
    s->evq[s->evq_n++] = (oamr_sm_event_in_t){ev, old, replay, false, 0u};
}

void oamr_base_safety_estop_diag(oamr_base_safety_t *s, bool released, uint64_t now_us)
{
    s->estop_diag_ok = released;
    s->estop_diag_us = now_us;
}

void oamr_base_safety_raise(oamr_base_safety_t *s, oamr_sm_event_t ev, uint8_t param)
{
    raise(s, ev, param, false);
}

/* ---- Inputs to events ------------------------------------------------------
 */

static bool drive_healthy(const oamr_base_safety_t *s)
{
    const oamr_drive_safety_view_t *v = &s->view;
    return s->view_valid && !s->param_failed && s->param_step >= PW_DONE && v->readback_all_match &&
           v->heartbeat_alive && !v->bus_off && v->statusword_valid && (v->statusword & 0x0008u) == 0u &&
           v->left_feedback_valid && v->right_feedback_valid && v->cia402_state != ST_FAULT &&
           v->cia402_state != ST_UNKNOWN;
}

static bool fresh(uint64_t at_us, uint64_t now_us, uint32_t limit_us)
{
    return limit_us != 0u && at_us != 0u && now_us >= at_us && (now_us - at_us) <= limit_us;
}

/* RESET NO2 (rev 5 5.1, 5.2): debounce, short press, held too long, 5 s. */
static void reset_input(oamr_base_safety_t *s, const oamr_base_safety_inputs_t *in, uint64_t now_us,
                        bool *short_press)
{
    const oamr_base_safety_cfg_t *c = &s->cfg;
    *short_press = false;
    if (!in->reset_valid) {
        if (!s->reset_missing) {
            s->reset_missing = true;
            raise(s, OAMR_SM_EV_INPUT_INVALID, OAMR_SM_SUB_MISSING, false);
        }
        s->reset_seen_low = false; /* arming needs a fresh low after a missing input */
        s->reset_stable = false;
        s->reset_raw = false;
        s->reset_raw_us = now_us;
        return;
    }
    s->reset_missing = false;
    if (in->reset_high != s->reset_raw) {
        s->reset_raw = in->reset_high;
        s->reset_raw_us = now_us;
    }
    if (s->reset_raw != s->reset_stable && now_us - s->reset_raw_us >= c->debounce_us) {
        s->reset_stable = s->reset_raw;
        if (s->reset_stable) {
            s->reset_pressed_us = s->reset_raw_us;
        } else {
            uint64_t held = s->reset_raw_us - s->reset_pressed_us;
            if (held < c->reset_invalid_us && s->reset_seen_low && !s->reset_invalid_sent) {
                *short_press = true;
            }
            s->reset_invalid_sent = false;
            s->reset_hold_sent = false;
            s->reset_seen_low = true;
        }
    }
    if (s->reset_stable) {
        uint64_t held = now_us - s->reset_pressed_us;
        if (held >= c->reset_invalid_us && !s->reset_invalid_sent) {
            s->reset_invalid_sent = true;
            raise(s, OAMR_SM_EV_INPUT_INVALID, OAMR_SM_SUB_RESET_HIGH, false);
        }
        if (c->reset_hold_action && held >= c->reset_hold_us && !s->reset_hold_sent) {
            s->reset_hold_sent = true;
            raise(s, OAMR_SM_EV_RESET_HOLD_5S, 0u, false);
        }
    } else if (!s->reset_raw) {
        s->reset_seen_low = true;
    }
}

/* SAFETY_OK (Y32): debounce and the 5.2 qualification of a short RESET:
 * qualified when SAFETY_OK is already high, or goes high and stays high for
 * qualify_hold_us within qualify_window_us after the release. */
static void safety_ok_input(oamr_base_safety_t *s, const oamr_base_safety_inputs_t *in, uint64_t now_us)
{
    if (!in->safety_ok_valid) {
        if (s->safety_prev_valid) {
            raise(s, OAMR_SM_EV_INPUT_INVALID, OAMR_SM_SUB_MISSING, false);
        }
        s->safety_prev_valid = false;
        s->safety_stable = false;
        s->safety_init = false;
        return;
    }
    if (!s->safety_init || in->safety_ok != s->safety_raw) {
        s->safety_raw = in->safety_ok;
        s->safety_raw_us = now_us;
    }
    bool settled = now_us - s->safety_raw_us >= s->cfg.debounce_us;
    bool was = s->safety_stable;
    if (!s->safety_init) {
        s->safety_init = true;
        s->safety_stable = false; /* unknown until debounced */
        s->safety_prev_valid = true;
        if (!in->safety_ok) {
            raise(s, OAMR_SM_EV_SAFETY_OK_LOW, 0u, false);
        }
        return;
    }
    if (settled && s->safety_raw != s->safety_stable) {
        s->safety_stable = s->safety_raw;
        if (s->safety_stable) {
            s->safety_high_since_us = s->safety_raw_us;
        }
    }
    if (!in->safety_ok && was) {
        /* Low acts immediately (no debounce on the stopping direction). */
        s->safety_stable = false;
        raise(s, OAMR_SM_EV_SAFETY_OK_LOW, 0u, false);
    }
    s->safety_prev_valid = true;
}

static void base_stopped_input(oamr_base_safety_t *s, const oamr_base_safety_inputs_t *in, uint64_t now_us)
{
    bool below = in->wheels_valid && isfinite(in->wheel_l_rad_s) && isfinite(in->wheel_r_rad_s) &&
                 fabsf(in->wheel_l_rad_s) < s->cfg.stop_wheel_rad_s &&
                 fabsf(in->wheel_r_rad_s) < s->cfg.stop_wheel_rad_s;
    bool was = (s->sm.cond & OAMR_SM_C_BASE_STOPPED) != 0u;
    if (!below) {
        s->stopped_since_valid = false;
    } else if (!s->stopped_since_valid) {
        s->stopped_since_valid = true;
        s->stopped_since_us = now_us;
    }
    bool stopped = s->stopped_since_valid && now_us - s->stopped_since_us >= s->cfg.stop_hold_us;
    oamr_sm_set_input(&s->sm, OAMR_SM_C_BASE_STOPPED, stopped);
    if (was && !stopped) {
        raise(s, OAMR_SM_EV_BASE_NOT_STOPPED, 0u, false);
    }
}

/* ---- Drive writes: one outstanding SDO download at a time ---------------- */

static bool tx(oamr_base_safety_t *s, const oamr_co_frame_t *f)
{
    if (s->send == NULL || !s->send(s->send_ctx, f)) {
        s->tx_failures += 1u;
        return false;
    }
    return true;
}

static bool sdo_write(oamr_base_safety_t *s, uint16_t index, uint8_t sub, uint32_t value, uint8_t size,
                      uint64_t now_us)
{
    oamr_co_frame_t f;
    if (s->sdo_busy || s->sdo_channel_free == NULL || !s->sdo_channel_free(s->sdo_ctx)) {
        return false;
    }
    if (!oamr_co_sdo_encode_download_expedited(s->cfg.drive_node_id, index, sub, value, size, &f) ||
        !tx(s, &f)) {
        return false;
    }
    s->sdo_busy = true;
    s->sdo_index = index;
    s->sdo_sub = sub;
    s->sdo_value = (uint16_t)value;
    s->sdo_sent_us = now_us;
    return true;
}

bool oamr_base_safety_on_frame(oamr_base_safety_t *s, const oamr_co_frame_t *f, uint64_t now_us)
{
    (void)now_us;
    if (!s->sdo_busy || f == NULL || f->extended || f->dlc != 8u ||
        f->id != OAMR_CO_COB_SDO_TX_BASE + s->cfg.drive_node_id) {
        return false;
    }
    uint16_t index = (uint16_t)(f->data[1] | ((uint16_t)f->data[2] << 8));
    if (index != s->sdo_index || f->data[3] != s->sdo_sub) {
        return false; /* not ours: the read-back scheduler's frame */
    }
    s->sdo_busy = false;
    if (f->data[0] == 0x60u) {
        s->sdo_ok += 1u;
        if (s->sdo_index == 0x6040u) {
            s->cia_ack += 1u;
        } else if (s->param_step < PW_DONE) {
            s->param_step += 1u;
        }
    } else {
        /* Abort or any other answer: write refused. Parameter writes stay at
         * the same step (retried on the next request); unknown denies. */
        s->sdo_aborts += 1u;
        if (s->sdo_index != 0x6040u) {
            /* A refused parameter write is final until the drive reboots:
             * no retry storm, motion denied (run_ok false). */
            s->param_failed = true;
            raise(s, OAMR_SM_EV_DRIVE_COMMS, OAMR_SM_DRIVE_CONFIG, false);
        }
    }
    return true;
}

static void sdo_timeouts(oamr_base_safety_t *s, uint64_t now_us)
{
    if (s->sdo_busy && (now_us < s->sdo_sent_us || now_us - s->sdo_sent_us >= s->cfg.sdo_timeout_us)) {
        s->sdo_busy = false;
        s->sdo_timeouts += 1u;
    }
}

/* PREPARE: NMT start and optional parameter writes, each once per drive boot.
 */
static bool prepare(oamr_base_safety_t *s, uint64_t now_us)
{
    const oamr_base_safety_cfg_t *c = &s->cfg;
    while (s->param_step < PW_DONE) {
        switch (s->param_step) {
        case PW_LINK_LOSS:
            if (c->link_loss_ms == 0u) {
                break;
            }
            (void)sdo_write(s, 0x2000u, 0u, c->link_loss_ms, 2u, now_us);
            return false;
        case PW_HEARTBEAT:
            if (c->heartbeat_ms == 0u) {
                break;
            }
            (void)sdo_write(s, 0x1017u, 0u, c->heartbeat_ms, 2u, now_us);
            return false;
        case PW_SAVE:
            if (!c->save_params) {
                break;
            }
            (void)sdo_write(s, 0x2010u, 0u, 1u, 2u, now_us);
            return false;
        case PW_NMT:
            if (c->nmt_start_drive) {
                oamr_co_frame_t f;
                (void)memset(&f, 0, sizeof(f));
                f.id = OAMR_CO_COB_NMT;
                f.dlc = 2u;
                f.data[0] = 0x01u; /* start remote node */
                f.data[1] = c->drive_node_id;
                if (!tx(s, &f)) {
                    return false;
                }
            }
            break;
        default:
            break;
        }
        s->param_step += 1u;
    }
    return true;
}

static void controlword(oamr_base_safety_t *s, uint16_t cw, uint64_t now_us)
{
    bool repeat = s->cw_last != cw || now_us - s->cia_sent_us >= s->cfg.cw_repeat_us;
    if (repeat && !s->sdo_busy && sdo_write(s, 0x6040u, 0u, cw, 2u, now_us)) {
        s->cw_last = cw;
        s->cia_sent_us = now_us;
        s->cw_sent += 1u;
    }
}

static void enter(oamr_base_safety_t *s, oamr_bs_cia_t next, uint64_t now_us)
{
    s->cia = next;
    s->cia_ack = 0u;
    s->cw_last = 0xFFFFu; /* forces a send */
    s->cia_sent_us = now_us;
}

/* One CiA 402 step per tick. Enable only when the state machine is in RUN
 * and the drive path asks; every other case drives towards disabled. */
static void cia402(oamr_base_safety_t *s, uint64_t now_us)
{
    uint8_t st = s->view_valid ? s->view.cia402_state : ST_UNKNOWN;
    /* NMT start and parameter writes come first, independent of the request:
     * without NMT start the drive sends no TPDO, so the statusword stays
     * invalid, inhibit stays non-zero and the request would never come.
     * Starting the node moves nothing: no controlword enables it. */
    if (s->param_failed) {
        return;
    }
    if (s->param_step < PW_DONE && !prepare(s, now_us)) {
        return;
    }
    if (s->fault_reset_req) {
        s->fault_reset_req = false;
        if (st == ST_FAULT && !s->sdo_busy) {
            /* One fault reset per qualified physical RESET press (rev 5 5.1):
             * the human acknowledgement also acknowledges the drive. */
            (void)sdo_write(s, 0x6040u, 0u, CW_FAULT_RESET, 2u, now_us);
            s->cw_sent += 1u;
            return;
        }
    }
    bool want = s->configured && s->cfg.motion_enable && s->sm.state == OAMR_SM_RUN &&
                s->request == OAMR_DRIVE_REQ_OPERATION_ENABLED;

    if (!want) {
        if (s->cia == OAMR_BS_CIA_IDLE || s->cia == OAMR_BS_CIA_PREPARE) {
            s->cia = OAMR_BS_CIA_IDLE;
            return;
        }
        if (s->cia != OAMR_BS_CIA_DISABLING) {
            enter(s, OAMR_BS_CIA_DISABLING, now_us);
        }
        if (st == ST_OPERATION_ENABLED || st == ST_SWITCHED_ON || st == ST_UNKNOWN) {
            /* Lock state: shutdown keeps the drive powered but disabled; the
             * hardwired E-stop removes power independently. */
            controlword(s, CW_SHUTDOWN, now_us);
        } else {
            s->cia = OAMR_BS_CIA_IDLE; /* confirmed READY, SWITCH_ON_DISABLED or FAULT */
        }
        return;
    }
    switch (s->cia) {
    case OAMR_BS_CIA_IDLE:
    case OAMR_BS_CIA_DISABLING:
        enter(s, OAMR_BS_CIA_PREPARE, now_us);
        s->request_us = now_us;
        /* fall through */
    case OAMR_BS_CIA_PREPARE:
        if (st == ST_FAULT) {
            break; /* no automatic fault reset: only on a RESET press */
        }
        enter(s, OAMR_BS_CIA_SHUTDOWN, now_us);
        controlword(s, CW_SHUTDOWN, now_us);
        break;
    case OAMR_BS_CIA_SHUTDOWN:
        if (st == ST_READY || st == ST_SWITCHED_ON) {
            enter(s, OAMR_BS_CIA_SWITCH_ON, now_us);
            controlword(s, CW_SWITCH_ON, now_us);
        } else {
            controlword(s, CW_SHUTDOWN, now_us);
        }
        break;
    case OAMR_BS_CIA_SWITCH_ON:
        if (st == ST_SWITCHED_ON) {
            enter(s, OAMR_BS_CIA_ENABLE, now_us);
            controlword(s, CW_ENABLE_OPERATION, now_us);
        } else {
            controlword(s, CW_SWITCH_ON, now_us);
        }
        break;
    case OAMR_BS_CIA_ENABLE:
        if (st == ST_OPERATION_ENABLED) {
            s->cia = OAMR_BS_CIA_ENABLED;
        } else {
            controlword(s, CW_ENABLE_OPERATION, now_us);
        }
        break;
    case OAMR_BS_CIA_ENABLED:
        if (st != ST_OPERATION_ENABLED) {
            /* Drive left OPERATION_ENABLED without being asked. */
            raise(s, OAMR_SM_EV_DRIVE_FAULT, 0u, false);
            enter(s, OAMR_BS_CIA_DISABLING, now_us);
        }
        break;
    default:
        enter(s, OAMR_BS_CIA_DISABLING, now_us);
        break;
    }
    if (s->cia != OAMR_BS_CIA_ENABLED && s->cia != OAMR_BS_CIA_DISABLING &&
        now_us - s->request_us > s->cfg.drive_timeout_us) {
        /* Controller-side timeout: OPERATION_ENABLED not reached in time. */
        s->drive_timeouts += 1u;
        raise(s, OAMR_SM_EV_DRIVE_COMMS, OAMR_SM_DRIVE_COMMS, false);
        enter(s, OAMR_BS_CIA_DISABLING, now_us);
    }
}

/* ---- Tick -----------------------------------------------------------------
 */

void oamr_base_safety_tick(oamr_base_safety_t *s, const oamr_base_safety_inputs_t *in, uint64_t now_us)
{
    const oamr_base_safety_cfg_t *c = &s->cfg;
    bool short_press = false;
    oamr_sm_state_t before = s->sm.state;

    s->in = *in;
    reset_input(s, in, now_us, &short_press);
    safety_ok_input(s, in, now_us);
    base_stopped_input(s, in, now_us);

    /* Fresh-input events, edge triggered. */
    bool host_fresh = fresh(s->host_us, now_us, c->host_timeout_us) && s->host_alive;
    if (s->host_alive && !host_fresh) {
        s->host_alive = false;
        raise(s, OAMR_SM_EV_SESSION_LOST, 0u, false);
    }
    bool diag_fresh = fresh(s->estop_diag_us, now_us, c->estop_diag_timeout_us);
    bool diag_ok = diag_fresh && s->estop_diag_ok;
    if (s->diag_was_ok && !diag_ok) {
        raise(s, OAMR_SM_EV_ESTOP_DIAG, 0u, false); /* released -> pressed, stale or lost */
    }
    s->diag_was_ok = diag_ok;
    if (s->cmd_stale_pending) {
        s->cmd_stale_pending = false;
        if (s->sm.state == OAMR_SM_RUN) {
            raise(s, OAMR_SM_EV_CMD_STALE, 0u, false);
        }
    }

    /* Level inputs of the table (#50 inputs). */
    bool run_ok = s->configured && c->motion_enable && s->safety_stable && diag_ok && host_fresh &&
                  in->bms_ok && drive_healthy(s) && in->safety_ok_valid && in->reset_valid;
    oamr_sm_set_input(&s->sm, OAMR_SM_C_RUN_OK, run_ok);
    bool charge_cmd = (s->sm.cond & OAMR_SM_C_CHARGE_CMD_PRESENT) != 0u;
    oamr_sm_set_input(&s->sm, OAMR_SM_C_ARMING_OK, s->reset_seen_low && !charge_cmd);
    /* 5.2: SAFETY_OK already high (debounced), or rises and holds within the
     * window after the release. Short presses wait in pending until then. */
    if (short_press) {
        s->qualifying = true;
        s->qualify_start_us = now_us;
    }
    if (s->qualifying) {
        /* Debounced high is high for at least debounce_us (20 ms = the 5.2
         * hold), so a stable high qualifies. */
        if (s->safety_stable && now_us - s->safety_high_since_us >= c->qualify_hold_us) {
            oamr_sm_set_input(&s->sm, OAMR_SM_C_QUALIFIED, true);
            raise(s, OAMR_SM_EV_RESET_SHORT, 0u, false);
            s->fault_reset_req = s->view_valid && s->view.cia402_state == ST_FAULT;
            s->qualifying = false;
        } else if (now_us - s->qualify_start_us > c->qualify_window_us) {
            oamr_sm_set_input(&s->sm, OAMR_SM_C_QUALIFIED, false);
            raise(s, OAMR_SM_EV_RESET_SHORT, 0u, false); /* row P4: not qualified */
            s->qualifying = false;
        }
    }
    oamr_sm_set_input(&s->sm, OAMR_SM_C_CHARGE_PRE_OK, false); /* charging is not part of
                                                                   this package: denies */
    raise(s, OAMR_SM_EV_RUN_ENTRY_CHECK, 0u, false);

    oamr_sm_step(&s->sm, s->evq, s->evq_n);
    s->evq_n = 0u;
    if (s->sm.state == OAMR_SM_RUN && before != OAMR_SM_RUN) {
        s->run_entry_us = now_us;
    }
    s->last_state = s->sm.state;

    /* Drive writes, only with motion enabled. With the default configuration
     * nothing below sends a frame. */
    if (!s->configured || !c->motion_enable) {
        return;
    }
    sdo_timeouts(s, now_us);
    bool need = s->cia != OAMR_BS_CIA_IDLE || s->sm.state == OAMR_SM_RUN || s->sdo_busy ||
                s->param_step < PW_DONE || s->fault_reset_req;
    if (s->sdo_hold != NULL && need != s->sdo_held) {
        s->sdo_held = need;
        s->sdo_hold(s->sdo_ctx, need);
    }
    cia402(s, now_us);
}

bool oamr_base_safety_drive_enabled(const oamr_base_safety_t *s)
{
    return s->cia == OAMR_BS_CIA_ENABLED;
}

const char *oamr_bs_cia_name(oamr_bs_cia_t c)
{
    static const char *const n[] = {"IDLE",   "PREPARE", "SHUTDOWN", "SWITCH_ON",
                                    "ENABLE", "ENABLED", "DISABLING"};
    return ((unsigned)c < sizeof(n) / sizeof(n[0])) ? n[c] : "?";
}

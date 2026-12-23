/* SPDX-License-Identifier: MIT */
#include "oamr/motion_supervisor.h"

#include <stddef.h>
#include <string.h>

static const uint16_t enable_cw[3] = {OAMR_CW_SHUTDOWN, OAMR_CW_SWITCH_ON, OAMR_CW_ENABLE_OPERATION};
static const oamr_cia402_t enable_want[3] = {OAMR_CIA402_READY_TO_SWITCH_ON, OAMR_CIA402_SWITCHED_ON, OAMR_CIA402_OPERATION_ENABLED};

oamr_cia402_t oamr_cia402_decode(uint16_t statusword)
{
    const uint16_t low4 = (uint16_t)(statusword & 0x4Fu);
    const uint16_t low6 = (uint16_t)(statusword & 0x6Fu);

    if (low4 == 0x00u) {
        return OAMR_CIA402_NOT_READY;
    }
    if (low4 == 0x40u) {
        return OAMR_CIA402_SWITCH_ON_DISABLED;
    }
    if (low6 == 0x21u) {
        return OAMR_CIA402_READY_TO_SWITCH_ON;
    }
    if (low6 == 0x23u) {
        return OAMR_CIA402_SWITCHED_ON;
    }
    if (low6 == 0x27u) {
        return OAMR_CIA402_OPERATION_ENABLED;
    }
    if (low6 == 0x07u) {
        return OAMR_CIA402_QUICK_STOP_ACTIVE;
    }
    if (low4 == 0x0Fu) {
        return OAMR_CIA402_FAULT_REACTION_ACTIVE;
    }
    if (low4 == 0x08u) {
        return OAMR_CIA402_FAULT;
    }
    return OAMR_CIA402_UNKNOWN;
}

const char *oamr_stop_cause_name(oamr_stop_cause_t cause)
{
    switch (cause) {
    case OAMR_STOP_NONE:
        return "none";
    case OAMR_STOP_BOOT:
        return "boot";
    case OAMR_STOP_Y32:
        return "y32";
    case OAMR_STOP_ZLAC_HEARTBEAT:
        return "zlac_heartbeat";
    case OAMR_STOP_HOST_HEARTBEAT:
        return "host_heartbeat";
    case OAMR_STOP_CMD_VEL_STALE:
        return "cmd_vel_stale";
    case OAMR_STOP_DRIVE_FAULT:
        return "drive_fault";
    case OAMR_STOP_READBACK:
        return "readback";
    case OAMR_STOP_FEEDBACK:
        return "feedback";
    case OAMR_STOP_BUS:
        return "bus";
    case OAMR_STOP_ENABLE_FAILED:
        return "enable_failed";
    case OAMR_STOP_PERMIT_DENIED:
        return "permit_denied";
    case OAMR_STOP_BATTERY:
        return "battery";
    default:
        return "unknown";
    }
}

/* The one table of the stop types (docs/hardware/stm32h723/zlac-motion-path.md section 5). */
oamr_stop_type_t oamr_stop_type(oamr_stop_cause_t cause)
{
    switch (cause) {
    case OAMR_STOP_CMD_VEL_STALE:
    case OAMR_STOP_HOST_HEARTBEAT:
    case OAMR_STOP_PERMIT_DENIED:
    case OAMR_STOP_BATTERY:
        return OAMR_STOP_TYPE_QUICK_STOP;
    case OAMR_STOP_Y32:
    case OAMR_STOP_ZLAC_HEARTBEAT:
    case OAMR_STOP_DRIVE_FAULT:
    case OAMR_STOP_READBACK:
    case OAMR_STOP_FEEDBACK:
    case OAMR_STOP_BUS:
    case OAMR_STOP_ENABLE_FAILED:
        return OAMR_STOP_TYPE_DISABLE_VOLTAGE;
    case OAMR_STOP_NONE:
    case OAMR_STOP_BOOT:
    case OAMR_STOP_COUNT:
    default:
        return OAMR_STOP_TYPE_NONE;
    }
}

void oamr_motion_init(oamr_motion_t *m, const oamr_motion_config_t *cfg, const oamr_motion_ops_t *ops)
{
    (void)memset(m, 0, sizeof(*m));
    if (cfg != NULL) {
        m->cfg = *cfg;
    }
    if (ops != NULL) {
        m->ops = *ops;
    }
    m->state = OAMR_MOTION_DISABLED;
    m->cause = OAMR_STOP_BOOT;
}

void oamr_motion_set_accept_clock(oamr_motion_t *m, uint64_t (*last_accept_us)(void *ctx))
{
    if (m != NULL) {
        m->accept_clock = last_accept_us;
    }
}

bool oamr_motion_permit(const oamr_motion_t *m)
{
    return m != NULL && m->state == OAMR_MOTION_ENABLED; /* in a quick stop the drive brakes at its own deceleration: only zero targets go out */
}

bool oamr_motion_force_zero_command(const oamr_motion_t *m)
{
    return m != NULL && m->state == OAMR_MOTION_STOPPING;
}

void oamr_motion_report(oamr_motion_t *m, oamr_stop_cause_t cause)
{
    if (m != NULL && m->pending == OAMR_STOP_NONE) {
        m->pending = cause;
    }
}

void oamr_motion_on_controlword_response(oamr_motion_t *m, bool ok)
{
    if (m == NULL) {
        return;
    }
    if (ok) {
        m->cw_acks += 1u;
    } else {
        m->cw_aborts += 1u;
        if (m->state == OAMR_MOTION_ENABLING) {
            m->pending = OAMR_STOP_ENABLE_FAILED; /* the drive refused a step of the sequence */
        }
    }
}

/* A new stop decision starts a new episode: nothing of the last one is kept as evidence. */
static void begin_episode(oamr_motion_t *m)
{
    m->stop_episode += 1u;
    m->first_frame_us = 0u;
    m->confirm_us = 0u;
    m->stop_cw_us = 0u;
    m->stop_tx_us = 0u;
    m->confirm_block = OAMR_CONFIRM_NONE;
    m->disable_cw_us = 0u;
    m->disable_tx_us = 0u;
    m->disable_confirm_us = 0u;
    m->disable_block = OAMR_CONFIRM_NONE;
    m->first_cw_set = false;
    m->first_request = 0u;
    m->disable_milestone_request = 0u;
    /* qs_request and disable_request are NOT cleared: they are the last request of each stop controlword that the controller accepted, whatever episode it was for. A new episode that finds
     * the last one still queued does not queue another behind it (independent firmware audit, 20 Dec round-5 closing check, B3). */
    (void)memset(&m->ev, 0, sizeof(m->ev));
}

/* The acceptance boundary of the frame that the controller took last: never earlier than the pass that asked for it. */
static uint64_t accepted_at(const oamr_motion_t *m, uint64_t now_us)
{
    const uint64_t t = (m->accept_clock != NULL) ? m->accept_clock(m->ops.ctx) : 0u;

    return (t > now_us) ? t : now_us;
}

/* The request is still queued in the controller (accepted, not finished). A retry of the same controlword would only queue a duplicate behind it. */
static bool request_queued(const oamr_motion_t *m, uint32_t request)
{
    uint64_t t = 0u;

    return request != 0u && m->ops.controlword_tx != NULL && m->ops.controlword_tx(m->ops.ctx, request, &t) == OAMR_MOTION_TX_PENDING;
}

static void evidence_block(oamr_motion_t *m, oamr_confirm_block_t why)
{
    m->ev.block = why;
    if (m->ev.first) {
        m->confirm_block = why;
    }
    if (m->ev.cw == OAMR_CW_DISABLE_VOLTAGE) {
        m->disable_block = why;
    }
}

/* The states from which the command changes the drive: only then can a later statusword show that the command was obeyed. */
static bool command_changes_state(uint16_t cw, oamr_cia402_t pre)
{
    if (cw == OAMR_CW_QUICK_STOP) {
        return pre == OAMR_CIA402_OPERATION_ENABLED;
    }
    return pre == OAMR_CIA402_OPERATION_ENABLED || pre == OAMR_CIA402_QUICK_STOP_ACTIVE || pre == OAMR_CIA402_SWITCHED_ON || pre == OAMR_CIA402_READY_TO_SWITCH_ON;
}

/* A stop controlword was accepted by the controller: follow THIS request. A retry of the command that is being followed does not change the request (the controller sends in order, the first is the
 * one that the drive answers) unless that request is known not to have gone out. */
static void arm_evidence(oamr_motion_t *m, uint16_t cw, uint64_t now_us, uint32_t request)
{
    if (m->ev.active && m->ev.cw == cw && !m->ev.done) {
        if (m->ev.block != OAMR_CONFIRM_NO_TX_EVIDENCE) {
            return;
        }
        m->ev.request = request;
        m->ev.enqueue_us = now_us;
        m->ev.tx_us = 0u;
        m->ev.block = (request == 0u) ? OAMR_CONFIRM_NO_TX_EVIDENCE : OAMR_CONFIRM_NONE;
        if (m->ev.first) {
            m->stop_cw_us = now_us;
            m->first_request = request;
            m->confirm_block = m->ev.block;
        }
        if (cw == OAMR_CW_DISABLE_VOLTAGE) {
            m->disable_cw_us = now_us;
            m->disable_milestone_request = request; /* the enqueue and the request of the disable milestone are set together, here and below, and nowhere else */
            m->disable_block = m->ev.block;
        }
        return;
    }
    if (m->ev.active && !m->ev.done && m->ev.block == OAMR_CONFIRM_NONE) {
        evidence_block(m, OAMR_CONFIRM_SUPERSEDED); /* the drive had not answered the earlier command when this one was sent */
    }
    (void)memset(&m->ev, 0, sizeof(m->ev));
    m->ev.active = true;
    m->ev.first = !m->first_cw_set;
    m->first_cw_set = true;
    m->ev.cw = cw;
    m->ev.request = request;
    m->ev.enqueue_us = now_us;
    m->ev.pre_state = m->obs_state;
    m->ev.session = m->session;
    if (m->ev.first) {
        m->stop_cw_us = now_us;
        m->first_request = request;
    }
    if (cw == OAMR_CW_DISABLE_VOLTAGE) {
        m->disable_cw_us = now_us;
        m->disable_milestone_request = request;
    }
    if (request == 0u) {
        evidence_block(m, OAMR_CONFIRM_NO_TX_EVIDENCE);
    } else if (m->obs_state == OAMR_CIA402_UNKNOWN) {
        evidence_block(m, OAMR_CONFIRM_NO_PRIOR_STATE);
    } else if (!command_changes_state(cw, m->obs_state)) {
        evidence_block(m, OAMR_CONFIRM_INDEPENDENT_STATE); /* already disabled, in a fault, restarting: whatever the drive shows next, it is not the answer to this command */
    }
}

static bool send_cw(oamr_motion_t *m, uint16_t cw, uint64_t now_us)
{
    if ((cw == OAMR_CW_QUICK_STOP || cw == OAMR_CW_DISABLE_VOLTAGE) && (m->state == OAMR_MOTION_DISABLING || m->state == OAMR_MOTION_STOPPING)) {
        /* The request of the same stop controlword that the controller accepted last is still queued (an earlier episode's, or this one's): that frame is the stop. Another copy behind it would
         * take an element that the stronger stop frame needs, and the elements kept for the stop are one per distinct stop frame (independent firmware audit, 20 Dec, B3). The evidence
         * follows that request. */
        const bool qs = (cw == OAMR_CW_QUICK_STOP);
        const uint32_t queued = request_queued(m, qs ? m->qs_request : m->disable_request) ? (qs ? m->qs_request : m->disable_request) : 0u;
        const uint64_t queued_us = qs ? m->qs_request_us : m->disable_request_us; /* the enqueue of that request, not this pass */

        if (queued != 0u) {
            m->last_cw = cw;
            m->stop_retries_coalesced += 1u;
            if (m->first_frame_us == 0u) {
                m->first_frame_us = queued_us;
            }
            arm_evidence(m, cw, queued_us, queued);
            return true;
        }
    }
    if (m->ops.send_controlword != NULL && m->ops.send_controlword(m->ops.ctx, cw)) {
        const uint64_t accepted_us = accepted_at(m, now_us); /* the enqueue is the acceptance boundary, not the time of the pass */
        const uint32_t request = (m->ops.last_controlword_request != NULL) ? m->ops.last_controlword_request(m->ops.ctx) : 0u;

        m->last_cw = cw;
        m->controlwords_sent += 1u;
        if (m->first_frame_us == 0u && (m->state == OAMR_MOTION_DISABLING || m->state == OAMR_MOTION_STOPPING)) {
            m->first_frame_us = accepted_us;
        }
        if (cw == OAMR_CW_QUICK_STOP) {
            m->qs_request = request;
            m->qs_request_us = accepted_us;
        } else if (cw == OAMR_CW_DISABLE_VOLTAGE) {
            m->disable_request = request;
            m->disable_request_us = accepted_us;
        } else {
            /* A command queued behind a stop controlword drains after it: that stop can no longer stand in for a later one (22 Dec follow-up check, F2). */
            m->qs_request = 0u;
            m->disable_request = 0u;
        }
        if ((cw == OAMR_CW_QUICK_STOP || cw == OAMR_CW_DISABLE_VOLTAGE) && (m->state == OAMR_MOTION_DISABLING || m->state == OAMR_MOTION_STOPPING)) {
            arm_evidence(m, cw, accepted_us, request);
        }
        return true;
    }
    return false;
}

/* Start the disable: the controlword first, the zero targets at once after it. */
static void go_disable(oamr_motion_t *m, oamr_stop_cause_t cause, uint64_t now_us)
{
    const bool was_stopping = (m->state == OAMR_MOTION_STOPPING);

    if (m->state == OAMR_MOTION_DISABLING) {
        return;
    }
    if (!was_stopping) {
        m->stop_us = now_us; /* a quick stop keeps the time its cause was seen, and the time of its first frame */
        m->cause = cause;
        m->stop_type = oamr_stop_type(cause);
        if (m->state == OAMR_MOTION_ENABLING) {
            m->stop_type = OAMR_STOP_TYPE_DISABLE_VOLTAGE; /* nothing is moving: no quick stop before "operation enabled" */
        }
    } else if (oamr_stop_type(cause) == OAMR_STOP_TYPE_DISABLE_VOLTAGE) {
        m->stop_type = OAMR_STOP_TYPE_DISABLE_VOLTAGE; /* an immediate cause during a quick stop wins */
    }
    m->qs_pending = false;
    m->state = OAMR_MOTION_DISABLING;
    if (!was_stopping) {
        begin_episode(m);
    }
    m->disable_attempts = 0u;
    m->disable_pending = true;
    m->step = 0u;
    m->step_sent = false;
    if (send_cw(m, OAMR_CW_DISABLE_VOLTAGE, now_us)) {
        m->disable_pending = false;
        m->disable_sent_us = now_us;
        m->disable_attempts = 1u;
    }
    if (m->ops.send_zero_targets != NULL && m->ops.send_zero_targets(m->ops.ctx) && m->first_frame_us == 0u) {
        m->first_frame_us = accepted_at(m, now_us);
    }
}

static void count_stop(oamr_motion_t *m, oamr_stop_cause_t cause)
{
    m->cause = cause;
    if (cause == OAMR_STOP_DRIVE_FAULT) {
        m->fault_latched = true; /* only a fault reset request clears it, never an enable */
    }
    m->stops[(unsigned)cause < (unsigned)OAMR_STOP_COUNT ? (unsigned)cause : 0u] += 1u;
}

/* The causes that need the drive stopped at once, in the order of priority; OAMR_STOP_NONE when there is none. */
static oamr_stop_cause_t immediate_cause(const oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    if (in->y32 != OAMR_Y32_STATE_CLOSED) {
        return OAMR_STOP_Y32;
    }
    if (!in->zlac_hb_alive) {
        return OAMR_STOP_ZLAC_HEARTBEAT;
    }
    if (in->drive_fault || (in->statusword_valid && (oamr_cia402_decode(in->statusword) == OAMR_CIA402_FAULT ||
                                                      oamr_cia402_decode(in->statusword) == OAMR_CIA402_FAULT_REACTION_ACTIVE))) {
        return OAMR_STOP_DRIVE_FAULT;
    }
    if (!in->bus_ok) {
        return OAMR_STOP_BUS;
    }
    if (!in->readback_match) {
        return OAMR_STOP_READBACK;
    }
    if (!in->feedback_valid) {
        return OAMR_STOP_FEEDBACK;
    }
    if (m->pending != OAMR_STOP_NONE) {
        return m->pending;
    }
    return OAMR_STOP_NONE;
}

/* The causes that stop an enabled drive with a quick stop (oamr_stop_type), in the order of priority; OAMR_STOP_NONE when there is none. */
static oamr_stop_cause_t controlled_cause(const oamr_motion_inputs_t *in)
{
    if (!in->host_alive) {
        return OAMR_STOP_HOST_HEARTBEAT;
    }
    if (!in->cmd_fresh) {
        return OAMR_STOP_CMD_VEL_STALE;
    }
    if (in->permit_denied) {
        return OAMR_STOP_PERMIT_DENIED;
    }
    if (in->battery_inhibit) {
        return OAMR_STOP_BATTERY;
    }
    return OAMR_STOP_NONE;
}

static uint32_t reject_reasons(const oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    uint32_t r = 0u;

    if (m->state != OAMR_MOTION_DISABLED) {
        return OAMR_REJECT_NOT_DISABLED;
    }
    if (in->y32 != OAMR_Y32_STATE_CLOSED) {
        r |= OAMR_REJECT_Y32;
    }
    if (!in->rulings_approved) {
        r |= OAMR_REJECT_RULINGS;
    }
    if (!in->readback_match) {
        r |= OAMR_REJECT_READBACK;
    }
    if (!in->zlac_hb_alive) {
        r |= OAMR_REJECT_ZLAC_HEARTBEAT;
    }
    if (!in->feedback_valid) {
        r |= OAMR_REJECT_FEEDBACK;
    }
    if (!in->host_alive) {
        r |= OAMR_REJECT_HOST_HEARTBEAT;
    }
    if (!in->cmd_fresh) {
        r |= OAMR_REJECT_NO_COMMAND;
    }
    if (!in->statusword_valid || oamr_cia402_decode(in->statusword) != OAMR_CIA402_SWITCH_ON_DISABLED || in->drive_fault) {
        r |= OAMR_REJECT_DRIVE_STATE;
    }
    if (!in->config_ok) {
        r |= OAMR_REJECT_CONFIG;
    }
    if (!in->drive_configured) {
        r |= OAMR_REJECT_NOT_CONFIGURED;
    }
    if (!in->bus_ok) {
        r |= OAMR_REJECT_BUS;
    }
    if (m->fault_latched || m->fr_pending) {
        r |= OAMR_REJECT_FAULT_LATCHED;
    }
    if (in->emcy_active) {
        r |= OAMR_REJECT_EMCY_ACTIVE;
    }
    if (in->battery_inhibit) {
        r |= OAMR_REJECT_BATTERY;
    }
    if (in->permit_denied) {
        r |= OAMR_REJECT_PERMIT;
    }
    return r;
}

static void tick_enabling(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    if (!m->step_sent) {
        if (send_cw(m, enable_cw[m->step], in->now_us)) {
            m->step_sent = true;
            m->step_us = in->now_us;
        } else if (in->now_us - m->step_us >= m->cfg.enable_step_timeout_us) {
            count_stop(m, OAMR_STOP_ENABLE_FAILED);
            go_disable(m, OAMR_STOP_ENABLE_FAILED, in->now_us);
        }
        return;
    }
    if (in->statusword_valid && oamr_cia402_decode(in->statusword) == enable_want[m->step]) {
        if (m->step == 2u) {
            m->state = OAMR_MOTION_ENABLED;
            m->enabled_us = in->now_us;
            m->cause = OAMR_STOP_NONE;
            return;
        }
        m->step = (uint8_t)(m->step + 1u);
        m->step_sent = false;
        m->step_us = in->now_us;
        tick_enabling(m, in); /* the next controlword goes out in the same pass: at most three levels */
        return;
    }
    if (in->now_us - m->step_us >= m->cfg.enable_step_timeout_us) {
        count_stop(m, OAMR_STOP_ENABLE_FAILED);
        go_disable(m, OAMR_STOP_ENABLE_FAILED, in->now_us);
    }
}

/* The first frame of a quick stop: the controlword and, at once, the zero targets. */
static void begin_quick_stop(oamr_motion_t *m, uint64_t now_us)
{
    m->qs_pending = true;
    m->qs_attempts = 0u;
    if (send_cw(m, OAMR_CW_QUICK_STOP, now_us)) {
        m->qs_pending = false;
        m->qs_sent_us = now_us;
        m->qs_attempts = 1u;
        m->quick_stops_sent += 1u;
    }
    if (m->ops.send_zero_targets != NULL && m->ops.send_zero_targets(m->ops.ctx) && m->first_frame_us == 0u) {
        m->first_frame_us = accepted_at(m, now_us);
    }
}

static void tick_stopping(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    oamr_cia402_t st = OAMR_CIA402_UNKNOWN;

    if (in->statusword_valid) {
        st = oamr_cia402_decode(in->statusword);
    }
    /* The command that did not go out, or that the drive did not follow (no "quick stop active" yet), is sent again - unless the previous request of it is still queued in the controller: a retry
     * would only queue a duplicate behind it and take an element that the stronger command needs (independent firmware audit, 19 Dec round-4 spot-check, "TX capacity"). */
    if (m->qs_pending || (st == OAMR_CIA402_OPERATION_ENABLED && in->now_us - m->qs_sent_us >= m->cfg.disable_retry_us)) {
        const bool again = !m->qs_pending;

        if (again && request_queued(m, m->qs_request)) {
            m->stop_retries_coalesced += 1u;
            m->qs_sent_us = in->now_us; /* the retry period starts again: the queued request is the attempt */
        } else {
            if (send_cw(m, OAMR_CW_QUICK_STOP, in->now_us)) {
                if (again) {
                    m->quick_stops_repeated += 1u;
                } else {
                    m->quick_stops_sent += 1u;
                }
                m->qs_pending = false;
                m->qs_sent_us = in->now_us;
                m->qs_attempts += 1u;
            }
            if (m->ops.send_zero_targets != NULL && m->ops.send_zero_targets(m->ops.ctx) && m->first_frame_us == 0u) {
                m->first_frame_us = accepted_at(m, in->now_us);
            }
        }
    }
    if (st == OAMR_CIA402_SWITCH_ON_DISABLED || st == OAMR_CIA402_NOT_READY) {
        m->state = OAMR_MOTION_DISABLED; /* the drive finished the quick stop by itself (its option code 605Ah): it is not confirmed as the answer to a command of ours */
        return;
    }
    if ((in->wheels_stopped && !m->qs_pending) || in->now_us - m->stop_us >= m->cfg.ramp_max_us) {
        go_disable(m, m->cause, in->now_us); /* transition 12: quick stop active to switch on disabled */
    }
}

/* A fault reset request (a change of fault_reset_seq) in DISABLED. It never enables and never takes the place of an enable request. */
static void fault_reset_request(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    uint32_t r = 0u;
    oamr_cia402_t st = OAMR_CIA402_UNKNOWN;

    m->fault_reset_requests += 1u;
    if (m->fr_pending) {
        m->fault_resets_ignored += 1u;
        return;
    }
    if (!in->bus_ok) {
        r |= OAMR_REJECT_BUS;
    }
    if (!in->zlac_hb_alive) {
        r |= OAMR_REJECT_ZLAC_HEARTBEAT;
    }
    if (!in->statusword_valid) {
        r |= OAMR_REJECT_DRIVE_STATE;
    } else {
        st = oamr_cia402_decode(in->statusword);
    }
    if (in->emcy_active) {
        r |= OAMR_REJECT_EMCY_ACTIVE; /* refused and consumed: no 0x0080, the latch stays (owner, 18 Dec) */
    }
    if (st == OAMR_CIA402_SWITCH_ON_DISABLED && in->drive_fault) {
        r |= OAMR_REJECT_DRIVE_STATE; /* the drive shows "switch on disabled" but a fault code is still reported: the fault has not gone */
    }
    if (r != 0u) {
        m->last_fault_reset_reject = r;
        m->fault_resets_refused += 1u;
        return;
    }
    if (st == OAMR_CIA402_FAULT) {
        if (send_cw(m, OAMR_CW_FAULT_RESET, in->now_us)) {
            m->fr_pending = true;
            m->fr_us = in->now_us;
        } else {
            m->last_fault_reset_reject = OAMR_REJECT_BUS; /* the controller did not take the frame: ask again */
            m->fault_resets_refused += 1u;
        }
    } else if (st == OAMR_CIA402_SWITCH_ON_DISABLED && m->fault_latched) {
        m->fault_latched = false; /* the drive recovered by itself (a power cycle): the latch is the supervisor's own memory */
        m->fault_resets_done += 1u;
    } else {
        m->fault_resets_ignored += 1u; /* nothing to reset in this state */
    }
}

static void fault_reset_progress(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    if (!m->fr_pending) {
        return;
    }
    if (in->statusword_valid && oamr_cia402_decode(in->statusword) == OAMR_CIA402_SWITCH_ON_DISABLED) {
        m->fr_pending = false;
        if (in->drive_fault) {
            m->last_fault_reset_reject = in->emcy_active ? OAMR_REJECT_EMCY_ACTIVE : OAMR_REJECT_DRIVE_STATE;
            m->fault_resets_failed += 1u; /* the drive shows "switch on disabled" but the fault persists (EMCY or a fault code): not a success, the latch stays */
        } else {
            m->fault_latched = false;
            m->fault_resets_done += 1u;
        }
    } else if (in->now_us - m->fr_us >= m->cfg.enable_step_timeout_us) {
        m->fr_pending = false;
        m->fault_resets_failed += 1u; /* the fault stays latched */
    }
}

static void tick_disabling(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    if (in->statusword_valid) {
        const oamr_cia402_t st = oamr_cia402_decode(in->statusword);
        if (st == OAMR_CIA402_SWITCH_ON_DISABLED || st == OAMR_CIA402_NOT_READY || st == OAMR_CIA402_FAULT ||
            st == OAMR_CIA402_FAULT_REACTION_ACTIVE) {
            m->state = OAMR_MOTION_DISABLED; /* the drive is not enabled: the supervisor may be asked again. That is not a confirmation of the command (see evaluate_evidence) */
            return;
        }
    }
    if (m->disable_pending || in->now_us - m->disable_sent_us >= m->cfg.disable_retry_us) {
        if (!m->disable_pending && request_queued(m, m->disable_request)) {
            m->stop_retries_coalesced += 1u; /* the previous disable is still queued: no duplicate behind it */
            m->disable_sent_us = in->now_us;
        } else {
            if (send_cw(m, OAMR_CW_DISABLE_VOLTAGE, in->now_us)) {
                if (!m->disable_pending) {
                    m->disables_unconfirmed += 1u;
                }
                m->disable_pending = false;
                m->disable_sent_us = in->now_us;
                m->disable_attempts += 1u;
            }
            if (m->ops.send_zero_targets != NULL && m->ops.send_zero_targets(m->ops.ctx) && m->first_frame_us == 0u) {
                m->first_frame_us = accepted_at(m, in->now_us);
            }
        }
    }
}

static void tick_core(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    oamr_stop_cause_t cause;

    if (m == NULL || in == NULL) {
        return;
    }
    switch (m->state) {
    case OAMR_MOTION_DISABLED:
        m->pending = OAMR_STOP_NONE;
        if (in->statusword_valid && oamr_cia402_decode(in->statusword) == OAMR_CIA402_FAULT) {
            m->fault_latched = true; /* the drive faulted by itself while disabled */
        }
        if (in->fault_reset_edge) {
            fault_reset_request(m, in);
        }
        fault_reset_progress(m, in);
        if (in->enable_edge) {
            const uint32_t r = reject_reasons(m, in);
            m->last_reject = r;
            if (r != 0u) {
                m->enables_rejected += 1u;
            } else {
                m->enables_accepted += 1u;
                m->state = OAMR_MOTION_ENABLING;
                m->step = 0u;
                m->step_sent = false;
                m->step_us = in->now_us;
                m->cause = OAMR_STOP_NONE;
                tick_enabling(m, in);
            }
        }
        return;
    case OAMR_MOTION_DISABLING:
        if (in->fault_reset_edge) {
            m->fault_reset_requests += 1u;
            m->fault_resets_ignored += 1u;
        }
        if (in->enable_edge) {
            m->last_reject = OAMR_REJECT_STOP_UNCONFIRMED;
            m->enables_rejected += 1u;
        }
        m->pending = OAMR_STOP_NONE;
        tick_disabling(m, in);
        return;
    case OAMR_MOTION_ENABLING:
    case OAMR_MOTION_ENABLED:
    case OAMR_MOTION_STOPPING:
        break;
    default:
        return;
    }
    if (in->enable_edge) {
        m->enables_ignored += 1u;
        m->last_reject = OAMR_REJECT_NOT_DISABLED;
    }
    if (in->fault_reset_edge) {
        m->fault_reset_requests += 1u;
        m->fault_resets_ignored += 1u; /* only a disabled supervisor takes a fault reset */
    }
    cause = immediate_cause(m, in);
    if (cause == OAMR_STOP_NONE && m->state == OAMR_MOTION_ENABLED && in->statusword_valid &&
        oamr_cia402_decode(in->statusword) != OAMR_CIA402_OPERATION_ENABLED) {
        cause = OAMR_STOP_ENABLE_FAILED; /* the drive left "operation enabled" by itself */
    }
    m->pending = OAMR_STOP_NONE;
    if (cause != OAMR_STOP_NONE) {
        count_stop(m, cause);
        go_disable(m, cause, in->now_us);
        return;
    }
    if (m->state == OAMR_MOTION_ENABLING) {
        const oamr_stop_cause_t c = controlled_cause(in);

        if (c != OAMR_STOP_NONE) {
            count_stop(m, c);
            go_disable(m, c, in->now_us); /* nothing moves yet: no quick stop */
            return;
        }
        tick_enabling(m, in);
        return;
    }
    if (m->state == OAMR_MOTION_ENABLED) {
        const oamr_stop_cause_t c = controlled_cause(in);

        if (c != OAMR_STOP_NONE) {
            count_stop(m, c);
            m->state = OAMR_MOTION_STOPPING;
            m->stop_us = in->now_us;
            m->stop_type = oamr_stop_type(c);
            begin_episode(m);
            begin_quick_stop(m, in->now_us); /* the first frame: the quick-stop controlword (transition 11) */
        }
        return;
    }
    /* STOPPING: the drive brakes at its own quick-stop deceleration; a cause above has already sent the state to DISABLING. */
    tick_stopping(m, in);
}

/* The statusword of this pass, as the state it shows (UNKNOWN when it is not fresh), and the drive's session. */
static void observe_statusword(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    m->obs_state = in->statusword_valid ? oamr_cia402_decode(in->statusword) : OAMR_CIA402_UNKNOWN;
    m->session = in->drive_session;
}

/* The confirmation by the drive (independent firmware audit, 19 Dec spot-check, finding H2). It comes ONLY from a statusword that was received after the controller reported THIS request
 * transmitted, in the same drive session, and that shows the state the command causes, the state before the request being one that the command changes. The receipt time stamped by the
 * receive path is the time of the confirmation, not the time of this pass. Everything else leaves the time at 0 and says why in the block. */
/* A transmission that the controller reported is recorded whether or not the drive can confirm it (independent firmware audit, 19 Dec round-4 spot-check, "H2 TX diagnostics"): the first stop
 * controlword of the episode and the disable voltage keep their own request, so that a blocked or superseded evidence does not hide a transmission that is known. */
static void record_known_tx(oamr_motion_t *m)
{
    uint64_t t = 0u;

    if (m->ops.controlword_tx == NULL) {
        return;
    }
    if (m->first_request != 0u && m->stop_tx_us == 0u && m->ops.controlword_tx(m->ops.ctx, m->first_request, &t) == OAMR_MOTION_TX_DONE && t != 0u && t >= m->stop_cw_us) {
        m->stop_tx_us = t;
    }
    t = 0u;
    if (m->disable_milestone_request != 0u && m->disable_tx_us == 0u && m->ops.controlword_tx(m->ops.ctx, m->disable_milestone_request, &t) == OAMR_MOTION_TX_DONE && t != 0u && t >= m->disable_cw_us) {
        m->disable_tx_us = t;
    }
}

static void evaluate_evidence(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    oamr_cia402_t st;
    oamr_cia402_t want;

    record_known_tx(m);
    if (!m->ev.active || m->ev.done || m->ev.block != OAMR_CONFIRM_NONE) {
        return;
    }
    if (m->ev.tx_us == 0u) {
        uint64_t tx_us = 0u;
        oamr_motion_tx_t r = OAMR_MOTION_TX_LOST;

        if (m->ops.controlword_tx != NULL) {
            r = m->ops.controlword_tx(m->ops.ctx, m->ev.request, &tx_us);
        }
        if (r == OAMR_MOTION_TX_PENDING) {
            return;
        }
        if (r != OAMR_MOTION_TX_DONE || tx_us == 0u || tx_us < m->ev.enqueue_us) {
            evidence_block(m, OAMR_CONFIRM_NO_TX_EVIDENCE);
            return;
        }
        m->ev.tx_us = tx_us;
        if (m->ev.first) {
            m->stop_tx_us = tx_us;
        }
        if (m->ev.cw == OAMR_CW_DISABLE_VOLTAGE) {
            m->disable_tx_us = tx_us;
        }
    }
    if (in->drive_session != m->ev.session) {
        evidence_block(m, OAMR_CONFIRM_SESSION_CHANGED);
        return;
    }
    if (!in->statusword_valid || in->statusword_us <= m->ev.tx_us) {
        return; /* nothing was received after the transmission yet (a cached or earlier statusword proves nothing) */
    }
    st = oamr_cia402_decode(in->statusword);
    want = (m->ev.cw == OAMR_CW_QUICK_STOP) ? OAMR_CIA402_QUICK_STOP_ACTIVE : OAMR_CIA402_SWITCH_ON_DISABLED;
    if (st == want) {
        m->ev.done = true;
        if (m->ev.first) {
            m->confirm_us = in->statusword_us;
        }
        if (m->ev.cw == OAMR_CW_DISABLE_VOLTAGE) {
            m->disable_confirm_us = in->statusword_us;
        }
        return;
    }
    switch (st) {
    case OAMR_CIA402_OPERATION_ENABLED:
    case OAMR_CIA402_QUICK_STOP_ACTIVE:
    case OAMR_CIA402_SWITCHED_ON:
    case OAMR_CIA402_READY_TO_SWITCH_ON:
        break; /* the drive has not got there yet */
    default:
        evidence_block(m, OAMR_CONFIRM_INDEPENDENT_STATE); /* a fault, a restart or a state that this command does not lead to: not an answer to it */
        break;
    }
}

void oamr_motion_tick(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    if (m == NULL || in == NULL) {
        return;
    }
    observe_statusword(m, in);
    tick_core(m, in);
    evaluate_evidence(m, in);
}

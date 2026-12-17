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
    default:
        return "unknown";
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

bool oamr_motion_permit(const oamr_motion_t *m)
{
    return m != NULL && (m->state == OAMR_MOTION_ENABLED || m->state == OAMR_MOTION_STOPPING);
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

static bool send_cw(oamr_motion_t *m, uint16_t cw, uint64_t now_us)
{
    if (m->ops.send_controlword != NULL && m->ops.send_controlword(m->ops.ctx, cw)) {
        m->last_cw = cw;
        m->controlwords_sent += 1u;
        if (m->first_frame_us == 0u && m->state == OAMR_MOTION_DISABLING) {
            m->first_frame_us = now_us;
        }
        return true;
    }
    return false;
}

/* Start the disable: the controlword first, the zero targets at once after it. */
static void go_disable(oamr_motion_t *m, oamr_stop_cause_t cause, uint64_t now_us)
{
    if (m->state == OAMR_MOTION_DISABLING) {
        return;
    }
    if (m->state != OAMR_MOTION_STOPPING) {
        m->stop_us = now_us; /* a controlled stop keeps the time its cause was seen */
        m->cause = cause;
    }
    
    m->state = OAMR_MOTION_DISABLING;
    m->first_frame_us = 0u;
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
        m->first_frame_us = now_us;
    }
}

static void count_stop(oamr_motion_t *m, oamr_stop_cause_t cause)
{
    m->cause = cause;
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

static void tick_disabling(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    if (in->statusword_valid) {
        const oamr_cia402_t st = oamr_cia402_decode(in->statusword);
        if (st == OAMR_CIA402_SWITCH_ON_DISABLED || st == OAMR_CIA402_NOT_READY || st == OAMR_CIA402_FAULT ||
            st == OAMR_CIA402_FAULT_REACTION_ACTIVE) {
            m->state = OAMR_MOTION_DISABLED;
            return;
        }
    }
    if (m->disable_pending || in->now_us - m->disable_sent_us >= m->cfg.disable_retry_us) {
        if (send_cw(m, OAMR_CW_DISABLE_VOLTAGE, in->now_us)) {
            if (!m->disable_pending) {
                m->disables_unconfirmed += 1u;
            }
            m->disable_pending = false;
            m->disable_sent_us = in->now_us;
            m->disable_attempts += 1u;
        }
        if (m->ops.send_zero_targets != NULL && m->ops.send_zero_targets(m->ops.ctx) && m->first_frame_us == 0u) {
            m->first_frame_us = in->now_us;
        }
    }
}

void oamr_motion_tick(oamr_motion_t *m, const oamr_motion_inputs_t *in)
{
    oamr_stop_cause_t cause;

    if (m == NULL || in == NULL) {
        return;
    }
    switch (m->state) {
    case OAMR_MOTION_DISABLED:
        m->pending = OAMR_STOP_NONE;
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
        if (!in->host_alive || !in->cmd_fresh) {
            const oamr_stop_cause_t c = !in->host_alive ? OAMR_STOP_HOST_HEARTBEAT : OAMR_STOP_CMD_VEL_STALE;
            count_stop(m, c);
            go_disable(m, c, in->now_us); /* nothing moves yet: no ramp */
            return;
        }
        tick_enabling(m, in);
        return;
    }
    if (m->state == OAMR_MOTION_ENABLED) {
        if (!in->host_alive || !in->cmd_fresh) {
            const oamr_stop_cause_t c = !in->host_alive ? OAMR_STOP_HOST_HEARTBEAT : OAMR_STOP_CMD_VEL_STALE;
            count_stop(m, c);
            m->state = OAMR_MOTION_STOPPING;
            m->stop_us = in->now_us;
        }
        return;
    }
    /* STOPPING: the ramp to zero; a cause above has already sent the state to DISABLING. */
    if (in->wheels_stopped || in->now_us - m->stop_us >= m->cfg.ramp_max_us) {
        go_disable(m, m->cause, in->now_us);
    }
}

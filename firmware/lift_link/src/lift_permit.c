/* SPDX-License-Identifier: MIT */
/* LANE H, needs two human approvals, one of them Evans. See lift_permit.h. */
#include "oamr/lift_permit.h"

#include <stdatomic.h>
#include <string.h>

/* ---- the snapshot protocol (lift_permit.h): an odd/even generation with fences around the payload ----------------------------------------------- */

bool oamr_arm_status_read(oamr_arm_load_fn load, void *ctx, oamr_arm_status_if_t *out, unsigned max_tries)
{
    uint32_t words[OAMR_ARM_STATUS_WORDS];
    unsigned tries;
    unsigned i;

    if (load == NULL || out == NULL) {
        return false;
    }
    for (tries = 0u; tries < max_tries; tries++) {
        uint32_t g1 = load(ctx, OAMR_ARM_COUNTER_INDEX);
        uint32_t g2;

        if ((g1 & 1u) != 0u) {
            continue; /* the producer is writing */
        }
        atomic_thread_fence(memory_order_acquire);
        for (i = 0u; i < OAMR_ARM_COUNTER_INDEX; i++) {
            words[i] = load(ctx, i);
        }
        atomic_thread_fence(memory_order_acquire);
        g2 = load(ctx, OAMR_ARM_COUNTER_INDEX);
        if (g2 == g1) {
            words[OAMR_ARM_COUNTER_INDEX] = g1;
            memcpy(out, words, sizeof(*out));
            return true;
        }
    }
    return false;
}

void oamr_arm_status_publish(oamr_arm_store_fn store, void *ctx, const oamr_arm_status_if_t *msg, uint32_t *generation)
{
    uint32_t words[OAMR_ARM_STATUS_WORDS];
    unsigned i;

    if (store == NULL || msg == NULL || generation == NULL) {
        return;
    }
    memcpy(words, msg, sizeof(words));
    store(ctx, OAMR_ARM_COUNTER_INDEX, *generation + 1u); /* odd: writing */
    atomic_thread_fence(memory_order_release);
    for (i = 0u; i < OAMR_ARM_COUNTER_INDEX; i++) {
        store(ctx, i, words[i]);
    }
    atomic_thread_fence(memory_order_release);
    *generation += 2u;
    store(ctx, OAMR_ARM_COUNTER_INDEX, *generation); /* even: complete */
}

void oamr_lift_permit_init(oamr_lift_permit_t *p, const oamr_lift_permit_cfg_t *cfg, uint64_t now_us)
{
    memset(p, 0, sizeof(*p));
    p->cfg = *cfg;
    oamr_base_permit_init(&p->core, &cfg->permit);
    oamr_motion_interlock_init(&p->interlock, cfg->bench_no_arms);
    p->start_us = now_us;
    p->started = true;
    p->reason = OAMR_PERMIT_BOOT;
    p->wire_reason = OAMR_LIFT_REASON_UNKNOWN;
    p->interlock_state = oamr_motion_interlock_peek(&p->interlock, &p->core, now_us);
}

static oamr_pose_t pose_of(uint32_t pose_class)
{
    return (pose_class < (uint32_t)OAMR_POSE_COUNT) ? (oamr_pose_t)pose_class : OAMR_POSE_UNKNOWN;
}

static bool report_ok(const oamr_arm_report_t *r, uint32_t session, bool have_seq, uint32_t last_seq)
{
    if (r->validity != OAMR_ARM_REPORT_VALID || session == 0u || r->session != session) {
        return false;
    }
    return !have_seq || (int32_t)(r->sequence - last_seq) > 0;
}

static oamr_arm_status_t to_core(const oamr_arm_report_t *r)
{
    oamr_arm_status_t a;

    a.pose = pose_of(r->pose_class);
    a.moving = (r->motion_state != OAMR_ARM_MOTION_IDLE);
    a.fault = (r->health != OAMR_ARM_HEALTH_OK);
    return a;
}

static void ingest_arms(oamr_lift_permit_t *p, const oamr_arm_status_if_t *a, uint64_t now_us)
{
    bool ok_l;
    bool ok_r;
    oamr_arm_status_t l = to_core(&a->left);
    oamr_arm_status_t r = to_core(&a->right);

    if ((a->update_counter & 1u) != 0u) {
        return; /* a write in progress is not a snapshot: only a complete generation (even) refreshes the evidence (finding H8) */
    }

    if (a->session_current != p->arm_session) {
        p->arm_session = a->session_current;
        p->have_seq_l = false;
        p->have_seq_r = false;
        p->session_changes++;
        oamr_base_permit_source_session(&p->core, OAMR_SRC_ARMS, a->session_current);
    }
    if (!p->counter_seen) {
        p->counter_seen = true; /* a counter that is there at start is stale RAM, not a message */
        p->last_counter = a->update_counter;
        return;
    }
    if (a->update_counter == p->last_counter) {
        return;
    }
    p->last_counter = a->update_counter;
    p->arm_messages++;
    ok_l = report_ok(&a->left, a->session_current, p->have_seq_l, p->last_seq_l);
    ok_r = report_ok(&a->right, a->session_current, p->have_seq_r, p->last_seq_r);
    if (ok_l) {
        p->have_seq_l = true;
        p->last_seq_l = a->left.sequence;
    }
    if (ok_r) {
        p->have_seq_r = true;
        p->last_seq_r = a->right.sequence;
    }
    if (!(ok_l && ok_r)) {
        p->arm_rejected++;
    }
    p->arm_msg_seq++;
    oamr_base_permit_arms(&p->core, a->session_current, p->arm_msg_seq, ok_l && ok_r, &l, &r, pose_of(a->bimanual_pose), now_us);
}

void oamr_lift_permit_update(oamr_lift_permit_t *p, const oamr_lift_inputs_t *in)
{
    uint64_t now_us = in->now_us;
    bool hold;

    p->updates++;
    oamr_base_permit_begin(&p->core);
    oamr_base_permit_base_stop(&p->core, in->base_stop);
    if (in->arms != NULL) {
        ingest_arms(p, in->arms, now_us);
    }
    oamr_base_permit_base_fault(&p->core, !in->base_health_ok || in->blocking_fault);
    oamr_base_permit_ctl017_link(&p->core, in->link_alive);
    oamr_base_permit_evaluate(&p->core, now_us);

    p->permit = p->core.permit;
    p->base_stopped = p->core.base_stopped;
    p->reason = p->core.reason;
    hold = (now_us >= p->start_us) && (now_us - p->start_us) < (uint64_t)p->cfg.unknown_hold_us;
    p->wire_reason = oamr_lift_reason_from_permit(p->core.reason, hold);
    p->interlock_state = oamr_motion_interlock_peek(&p->interlock, &p->core, now_us);
}

bool oamr_lift_permit_wheel_command_allowed(oamr_lift_permit_t *p, uint64_t now_us)
{
    return oamr_interlock_allows(oamr_motion_interlock_check(&p->interlock, &p->core, now_us));
}

oamr_base_stop_evidence_t oamr_lift_stop_evidence(bool feedback_valid, bool wheels_below, bool stopped)
{
    if (!feedback_valid) {
        return OAMR_STOP_EVIDENCE_UNKNOWN; /* unknown is never stopped */
    }
    if (stopped) {
        return OAMR_STOP_EVIDENCE_STOPPED;
    }
    return wheels_below ? OAMR_STOP_EVIDENCE_NOT_QUALIFIED : OAMR_STOP_EVIDENCE_MOVING;
}

void oamr_lift_permit_aux(const oamr_lift_permit_t *p, uint32_t permit_stale_ms, uint32_t aux_period_ms, oamr_lift_aux_t *out)
{
    out->known = (p->wire_reason != OAMR_LIFT_REASON_UNKNOWN);
    out->permit = p->permit;
    out->reason_code = (uint16_t)p->wire_reason;
    out->max_age_ms = permit_stale_ms + aux_period_ms;
}

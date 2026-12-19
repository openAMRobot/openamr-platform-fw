/* SPDX-License-Identifier: MIT */
/* LANE H, needs two human approvals, one of them Evans. See base_permit.h. */
#include "oamr/base_permit.h"

#include <string.h>

const char *const oamr_permit_reason_names[OAMR_PERMIT_REASON_COUNT] = {"OK",
                                                                        "BOOT",
                                                                        "NOT_CONFIGURED",
                                                                        "BASE_FEEDBACK_INVALID",
                                                                        "BASE_MOVING",
                                                                        "BASE_STOP_NOT_QUALIFIED",
                                                                        "ARM_STATUS_MISSING",
                                                                        "ARM_STATUS_STALE",
                                                                        "ARM_CONTROLLER_FAULT",
                                                                        "ARM_MOTION_ACTIVE",
                                                                        "ARM_POSE_UNSAFE",
                                                                        "BASE_FAULT",
                                                                        "CTL017_LINK_LOST"};
const char *const oamr_reject_names[4] = {"WRONG_SESSION", "INVALID", "DUPLICATE", "OUT_OF_ORDER"};

void oamr_base_permit_init(oamr_base_permit_t *p, const oamr_base_permit_cfg_t *cfg)
{
    memset(p, 0, sizeof(*p));
    if (cfg != NULL) {
        p->cfg = *cfg;
    }
    oamr_base_permit_boot(p);
}

void oamr_base_permit_boot(oamr_base_permit_t *p)
{
    oamr_base_permit_cfg_t cfg = p->cfg;
    memset(p, 0, sizeof(*p));
    p->cfg = cfg;
    p->permit = false;
    p->ctl_link_ok = false;
    p->reason = OAMR_PERMIT_BOOT;
}

void oamr_base_permit_begin(oamr_base_permit_t *p)
{
    p->rej_n = 0u;
}

void oamr_base_permit_source_session(oamr_base_permit_t *p, oamr_permit_src_t src, uint32_t session)
{
    if ((unsigned)src >= OAMR_SRC_COUNT) {
        return;
    }
    memset(&p->src[src], 0, sizeof(p->src[src]));
    p->src[src].session = session;
}

/* Returns -1 when accepted, else the rejection code. Fail closed: any rejection drops the sample (INTERPRETATION of #20, as in the
 * #50 model). */
static int accept(oamr_permit_source_t *s, uint32_t session, uint32_t seq, bool valid)
{
    if (s->session == 0u || session != s->session) {
        return OAMR_REJ_WRONG_SESSION;
    }
    if (!valid) {
        s->has_sample = false;
        return OAMR_REJ_INVALID;
    }
    if (s->has_seq && seq == s->last_seq) {
        return OAMR_REJ_DUPLICATE;
    }
    if (s->has_seq && seq < s->last_seq) {
        return OAMR_REJ_OUT_OF_ORDER;
    }
    return -1;
}

static void reject(oamr_base_permit_t *p, oamr_permit_src_t src, int why)
{
    p->src[src].has_sample = false;
    if (p->rej_n < OAMR_PERMIT_MAX_REJECTIONS) {
        p->rej_src[p->rej_n] = (uint8_t)src;
        p->rej_why[p->rej_n] = (uint8_t)why;
        p->rej_n++;
    }
}

void oamr_base_permit_base_stop(oamr_base_permit_t *p, oamr_base_stop_evidence_t evidence)
{
    p->stop = ((unsigned)evidence <= (unsigned)OAMR_STOP_EVIDENCE_STOPPED) ? evidence : OAMR_STOP_EVIDENCE_UNKNOWN;
}

void oamr_base_permit_arms(oamr_base_permit_t *p, uint32_t session, uint32_t seq, bool valid, const oamr_arm_status_t *left,
                           const oamr_arm_status_t *right, oamr_pose_t bimanual, uint64_t now_us)
{
    oamr_permit_source_t *s = &p->src[OAMR_SRC_ARMS];
    int why = accept(s, session, seq, valid);

    if (why >= 0) {
        reject(p, OAMR_SRC_ARMS, why);
        return;
    }
    s->has_seq = true;
    s->last_seq = seq;
    s->has_sample = true;
    s->rx_us = now_us;
    s->left = *left;
    s->right = *right;
    s->bimanual = bimanual;
}

void oamr_base_permit_base_fault(oamr_base_permit_t *p, bool active)
{
    p->base_fault = active;
}

void oamr_base_permit_ctl017_link(oamr_base_permit_t *p, bool ok)
{
    p->ctl_link_ok = ok;
}

static bool fresh(const oamr_permit_source_t *s, uint64_t now_us, uint32_t stale_us)
{
    return s->has_sample && now_us >= s->rx_us && (now_us - s->rx_us) <= stale_us;
}

/* OD-6: STOWED is the only permitted pose. */
static bool pose_ok(oamr_pose_t pose)
{
    return pose == OAMR_POSE_STOWED;
}

static oamr_permit_reason_t arm_reason(const oamr_arm_status_t *a)
{
    if (a->fault) {
        return OAMR_PERMIT_ARM_CONTROLLER_FAULT;
    }
    if (a->moving) {
        return OAMR_PERMIT_ARM_MOTION_ACTIVE;
    }
    if (!pose_ok(a->pose)) {
        return OAMR_PERMIT_ARM_POSE_UNSAFE;
    }
    return OAMR_PERMIT_OK;
}

oamr_permit_reason_t oamr_base_permit_arm_reason(const oamr_base_permit_t *p, uint64_t now_us)
{
    const oamr_permit_source_t *a = &p->src[OAMR_SRC_ARMS];
    oamr_permit_reason_t r;

    if (p->cfg.arm_stale_us == 0u) {
        return OAMR_PERMIT_NOT_CONFIGURED;
    }
    if (!a->has_sample) {
        return OAMR_PERMIT_ARM_STATUS_MISSING;
    }
    if (!fresh(a, now_us, p->cfg.arm_stale_us)) {
        return OAMR_PERMIT_ARM_STATUS_STALE;
    }
    r = arm_reason(&a->left);
    if (r == OAMR_PERMIT_OK) {
        r = arm_reason(&a->right);
    }
    if (r == OAMR_PERMIT_OK && !pose_ok(a->bimanual)) {
        r = OAMR_PERMIT_ARM_POSE_UNSAFE;
    }
    return r;
}

void oamr_base_permit_evaluate(oamr_base_permit_t *p, uint64_t now_us)
{
    bool was = p->permit;
    oamr_permit_reason_t r = OAMR_PERMIT_OK;

    p->base_stopped = false;
    if (!p->cfg.configured) {
        r = OAMR_PERMIT_NOT_CONFIGURED;
    }
    if (r == OAMR_PERMIT_OK) {
        switch (p->stop) {
        case OAMR_STOP_EVIDENCE_STOPPED:
            p->base_stopped = true;
            break;
        case OAMR_STOP_EVIDENCE_NOT_QUALIFIED:
            r = OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED;
            break;
        case OAMR_STOP_EVIDENCE_MOVING:
            r = OAMR_PERMIT_BASE_MOVING;
            break;
        case OAMR_STOP_EVIDENCE_UNKNOWN:
        default:
            r = OAMR_PERMIT_BASE_FEEDBACK_INVALID;
            break;
        }
    }
    if (r == OAMR_PERMIT_OK) {
        r = oamr_base_permit_arm_reason(p, now_us);
    }
    if (r == OAMR_PERMIT_OK && p->base_fault) {
        r = OAMR_PERMIT_BASE_FAULT;
    }
    if (r == OAMR_PERMIT_OK && !p->ctl_link_ok) {
        r = OAMR_PERMIT_CTL017_LINK_LOST;
    }
    p->permit = (r == OAMR_PERMIT_OK);
    p->reason = r;
    p->stop_request = was && !p->permit;
}

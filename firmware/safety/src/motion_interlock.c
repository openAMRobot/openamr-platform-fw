/* SPDX-License-Identifier: MIT */
/* LANE H, needs two human approvals, one of them Evans. See motion_interlock.h. */
#include "oamr/motion_interlock.h"

#include <string.h>

static const char *const names[OAMR_INTERLOCK_DECISION_COUNT] = {
    "ALLOW", "ALLOW_BENCH_NO_ARMS", "DENY_NOT_CONFIGURED", "DENY_ARM_STATUS_MISSING", "DENY_ARM_STATUS_STALE",
    "DENY_ARM_POSE_UNSAFE", "DENY_ARM_MOTION_ACTIVE", "DENY_ARM_CONTROLLER_FAULT"};

const char *oamr_interlock_decision_name(oamr_interlock_decision_t d)
{
    return ((unsigned)d < (unsigned)OAMR_INTERLOCK_DECISION_COUNT) ? names[d] : "INVALID";
}

void oamr_motion_interlock_init(oamr_motion_interlock_t *il, bool bench_no_arms)
{
    memset(il, 0, sizeof(*il));
    il->bench_no_arms = bench_no_arms;
    il->last = OAMR_INTERLOCK_DENY_ARM_STATUS_MISSING;
}

static oamr_interlock_decision_t from_reason(oamr_permit_reason_t r)
{
    switch (r) {
    case OAMR_PERMIT_OK:
        return OAMR_INTERLOCK_ALLOW;
    case OAMR_PERMIT_ARM_STATUS_MISSING:
        return OAMR_INTERLOCK_DENY_ARM_STATUS_MISSING;
    case OAMR_PERMIT_ARM_STATUS_STALE:
        return OAMR_INTERLOCK_DENY_ARM_STATUS_STALE;
    case OAMR_PERMIT_ARM_POSE_UNSAFE:
        return OAMR_INTERLOCK_DENY_ARM_POSE_UNSAFE;
    case OAMR_PERMIT_ARM_MOTION_ACTIVE:
        return OAMR_INTERLOCK_DENY_ARM_MOTION_ACTIVE;
    case OAMR_PERMIT_ARM_CONTROLLER_FAULT:
        return OAMR_INTERLOCK_DENY_ARM_CONTROLLER_FAULT;
    case OAMR_PERMIT_NOT_CONFIGURED:
    default:
        return OAMR_INTERLOCK_DENY_NOT_CONFIGURED; /* anything that is not a clear "OK" denies */
    }
}

oamr_interlock_decision_t oamr_motion_interlock_peek(const oamr_motion_interlock_t *il, const oamr_base_permit_t *evidence, uint64_t now_us)
{
    if (il->bench_no_arms) {
        return OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS;
    }
    if (evidence == NULL) {
        return OAMR_INTERLOCK_DENY_NOT_CONFIGURED;
    }
    return from_reason(oamr_base_permit_arm_reason(evidence, now_us));
}

oamr_interlock_decision_t oamr_motion_interlock_check(oamr_motion_interlock_t *il, const oamr_base_permit_t *evidence, uint64_t now_us)
{
    oamr_interlock_decision_t d = oamr_motion_interlock_peek(il, evidence, now_us);

    if (d == OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS) {
        il->bench_skips++;
    }
    il->checks++;
    il->last = d;
    il->by_decision[d]++;
    if (oamr_interlock_allows(d)) {
        il->allowed++;
    } else {
        il->denied++;
    }
    return d;
}

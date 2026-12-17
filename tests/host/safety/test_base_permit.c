/* SPDX-License-Identifier: MIT */
/* The base permit producer (firmware/safety/src/base_permit.c): the cases of the H723 phase 3 on top of the #84 vectors. */
#include "test_harness.h"

#include "oamr/base_permit.h"

#include <math.h>
#include <string.h>

#define MS(x) ((uint64_t)(x) * 1000u)
#define HOLD_US 500000u
#define WHEEL_STALE_US 100000u
#define ARM_STALE_US 200000u
#define WHEEL_MAX 0.1f /* the unit of the samples here is arbitrary: the limit is what counts */

static oamr_base_permit_cfg_t board_cfg(void)
{
    oamr_base_permit_cfg_t c;

    memset(&c, 0, sizeof(c));
    c.configured = true;
    c.stop_wheel_max = WHEEL_MAX;
    c.stop_hold_us = HOLD_US;
    c.wheel_stale_us = WHEEL_STALE_US;
    c.arm_stale_us = ARM_STALE_US;
    return c;
}

static const oamr_arm_status_t stowed = {OAMR_POSE_STOWED, false, false};

typedef struct {
    oamr_base_permit_t p;
    uint32_t seq;
    uint32_t aseq;
} rig_t;

static void rig_init(rig_t *r, const oamr_base_permit_cfg_t *cfg)
{
    memset(r, 0, sizeof(*r));
    oamr_base_permit_init(&r->p, cfg);
    oamr_base_permit_source_session(&r->p, OAMR_SRC_LEFT, 1u);
    oamr_base_permit_source_session(&r->p, OAMR_SRC_RIGHT, 1u);
    oamr_base_permit_source_session(&r->p, OAMR_SRC_ARMS, 7u);
    oamr_base_permit_ctl017_link(&r->p, true);
}

static void feed_wheels(rig_t *r, float vl, float vr, uint64_t now)
{
    r->seq++;
    oamr_base_permit_wheel(&r->p, OAMR_SRC_LEFT, 1u, r->seq, true, vl, now);
    oamr_base_permit_wheel(&r->p, OAMR_SRC_RIGHT, 1u, r->seq, true, vr, now);
}

static void feed_arms(rig_t *r, oamr_arm_status_t l, oamr_arm_status_t rt, oamr_pose_t bi, uint64_t now)
{
    r->aseq++;
    oamr_base_permit_arms(&r->p, 7u, r->aseq, true, &l, &rt, bi, now);
}

/* Stopped wheels and STOWED arms every 20 ms from t = 0 through t_end; evaluates at each step. Returns the time of the first permit or 0. */
static uint64_t run_good(rig_t *r, uint64_t t_end)
{
    uint64_t t;
    uint64_t first = 0u;

    for (t = 0u; t <= t_end; t += MS(20)) {
        oamr_base_permit_begin(&r->p);
        feed_wheels(r, 0.0f, 0.0f, t);
        feed_arms(r, stowed, stowed, OAMR_POSE_STOWED, t);
        oamr_base_permit_evaluate(&r->p, t);
        if (r->p.permit && first == 0u) {
            first = t;
        }
    }
    return first;
}

static void test_grant_needs_the_hold_time_and_fresh_stowed_arms(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();

    rig_init(&r, &cfg);
    CHECK(!r.p.permit);
    CHECK(r.p.reason == OAMR_PERMIT_BOOT);
    CHECK(run_good(&r, MS(1000)) == MS(500)); /* the first evaluation with complete evidence starts the hold: 500 ms later it grants */
    CHECK(r.p.permit);
    CHECK(r.p.reason == OAMR_PERMIT_OK);
    CHECK(r.p.base_stopped);
}

static void test_the_hold_is_exact_to_the_microsecond(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();

    cfg.wheel_stale_us = 1000000u;
    cfg.arm_stale_us = 1000000u;
    rig_init(&r, &cfg);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, 0u);
    feed_wheels(&r, 0.0f, 0.0f, 0u);
    oamr_base_permit_evaluate(&r.p, 0u);
    CHECK(r.p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED);
    oamr_base_permit_evaluate(&r.p, HOLD_US - 1u);
    CHECK(!r.p.permit);
    CHECK(r.p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED);
    CHECK(!r.p.base_stopped);
    oamr_base_permit_evaluate(&r.p, HOLD_US);
    CHECK(r.p.permit);
}

static void test_each_wheel_is_judged_on_its_own(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();
    float below = WHEEL_MAX * 0.99f;

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    /* just below the limit on both wheels, in opposite directions: both wheels are below 1 unit, the base is "stopped" by this rule */
    oamr_base_permit_begin(&r.p);
    feed_wheels(&r, below, -below, MS(1020));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1020));
    oamr_base_permit_evaluate(&r.p, MS(1020));
    CHECK(r.p.permit);
    /* the limit itself is "moving" (>=), on either wheel and in either direction */
    feed_wheels(&r, WHEEL_MAX, 0.0f, MS(1040));
    oamr_base_permit_evaluate(&r.p, MS(1040));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BASE_MOVING);
    CHECK(r.p.stop_request); /* a permit that went from true to false */
    feed_wheels(&r, 0.0f, -WHEEL_MAX, MS(1060));
    oamr_base_permit_evaluate(&r.p, MS(1060));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_MOVING);
    CHECK(!r.p.stop_request);
    /* NaN is moving */
    feed_wheels(&r, NAN, 0.0f, MS(1080));
    oamr_base_permit_evaluate(&r.p, MS(1080));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_MOVING);
}

static void test_motion_restarts_the_hold(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();
    uint64_t t;

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(600));
    CHECK(r.p.permit);
    feed_wheels(&r, 1.0f, 1.0f, MS(620));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(620));
    oamr_base_permit_evaluate(&r.p, MS(620));
    CHECK(!r.p.permit);
    for (t = MS(640); t < MS(640) + HOLD_US; t += MS(20)) {
        feed_wheels(&r, 0.0f, 0.0f, t);
        feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, t);
        oamr_base_permit_evaluate(&r.p, t);
        CHECK(!r.p.permit); /* 480 ms of standstill is not 500 ms */
    }
    feed_wheels(&r, 0.0f, 0.0f, t);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, t);
    oamr_base_permit_evaluate(&r.p, t);
    CHECK(r.p.permit);
}

static void test_invalid_or_stale_feedback_is_not_stopped(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    /* stale: no new wheel sample for more than the stale time */
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1100));
    oamr_base_permit_evaluate(&r.p, MS(1000) + WHEEL_STALE_US);
    CHECK(r.p.permit); /* exactly at the limit: still fresh */
    oamr_base_permit_evaluate(&r.p, MS(1000) + WHEEL_STALE_US + 1u);
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID);
    CHECK(!r.p.base_stopped);
    /* a wheel sample marked invalid restarts the qualification */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    oamr_base_permit_begin(&r.p);
    r.seq++;
    oamr_base_permit_wheel(&r.p, OAMR_SRC_LEFT, 1u, r.seq, false, 0.0f, MS(1020));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1020));
    oamr_base_permit_evaluate(&r.p, MS(1020));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID);
    CHECK(r.p.rej_n >= 1u && r.p.rej_why[0] == OAMR_REJ_INVALID);
    feed_wheels(&r, 0.0f, 0.0f, MS(1040));
    oamr_base_permit_evaluate(&r.p, MS(1040));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED); /* the hold starts again */
}

static void test_only_stowed_is_a_permitted_pose(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();
    oamr_pose_t poses[3] = {OAMR_POSE_CARRY, OAMR_POSE_OTHER, OAMR_POSE_UNKNOWN};
    unsigned i;

    for (i = 0u; i < 3u; i++) {
        oamr_arm_status_t bad = {poses[i], false, false};

        rig_init(&r, &cfg);
        (void)run_good(&r, MS(1000));
        CHECK(r.p.permit);
        feed_wheels(&r, 0.0f, 0.0f, MS(1020));
        feed_arms(&r, bad, stowed, OAMR_POSE_STOWED, MS(1020));
        oamr_base_permit_evaluate(&r.p, MS(1020));
        CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_POSE_UNSAFE);
        feed_arms(&r, stowed, bad, OAMR_POSE_STOWED, MS(1040));
        feed_wheels(&r, 0.0f, 0.0f, MS(1040));
        oamr_base_permit_evaluate(&r.p, MS(1040));
        CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_POSE_UNSAFE);
        feed_arms(&r, stowed, stowed, poses[i], MS(1060)); /* the combined pose counts as well */
        feed_wheels(&r, 0.0f, 0.0f, MS(1060));
        oamr_base_permit_evaluate(&r.p, MS(1060));
        CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_POSE_UNSAFE);
        CHECK(r.p.base_stopped); /* the base itself is still qualified as stopped */
    }
}

static void test_arm_motion_and_fault(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();
    oamr_arm_status_t moving = {OAMR_POSE_STOWED, true, false};
    oamr_arm_status_t faulted = {OAMR_POSE_STOWED, false, true};
    oamr_arm_status_t both = {OAMR_POSE_STOWED, true, true};

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    feed_wheels(&r, 0.0f, 0.0f, MS(1020));
    feed_arms(&r, stowed, moving, OAMR_POSE_STOWED, MS(1020));
    oamr_base_permit_evaluate(&r.p, MS(1020));
    CHECK(r.p.reason == OAMR_PERMIT_ARM_MOTION_ACTIVE);
    feed_wheels(&r, 0.0f, 0.0f, MS(1040));
    feed_arms(&r, faulted, stowed, OAMR_POSE_STOWED, MS(1040));
    oamr_base_permit_evaluate(&r.p, MS(1040));
    CHECK(r.p.reason == OAMR_PERMIT_ARM_CONTROLLER_FAULT);
    feed_wheels(&r, 0.0f, 0.0f, MS(1060));
    feed_arms(&r, both, stowed, OAMR_POSE_STOWED, MS(1060));
    oamr_base_permit_evaluate(&r.p, MS(1060));
    CHECK(r.p.reason == OAMR_PERMIT_ARM_CONTROLLER_FAULT); /* a fault is named before motion */
}

static void test_arm_freshness_missing_and_stale(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();
    uint64_t t;

    rig_init(&r, &cfg);
    for (t = 0u; t <= MS(1000); t += MS(20)) {
        feed_wheels(&r, 0.0f, 0.0f, t); /* no ArmStatus at all */
        oamr_base_permit_evaluate(&r.p, t);
    }
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_STATUS_MISSING);
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(1000)) == OAMR_PERMIT_ARM_STATUS_MISSING);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1000));
    feed_wheels(&r, 0.0f, 0.0f, MS(1000));
    oamr_base_permit_evaluate(&r.p, MS(1000));
    CHECK(r.p.permit);
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(1000) + ARM_STALE_US) == OAMR_PERMIT_OK);
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(1000) + ARM_STALE_US + 1u) == OAMR_PERMIT_ARM_STATUS_STALE);
    feed_wheels(&r, 0.0f, 0.0f, MS(1000) + ARM_STALE_US + 1u);
    oamr_base_permit_evaluate(&r.p, MS(1000) + ARM_STALE_US + 1u);
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_STATUS_STALE);
    CHECK(r.p.stop_request);
    /* a receipt time in the future is not fresh */
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(900)) == OAMR_PERMIT_ARM_STATUS_STALE);
}

static void test_session_and_sequence_rules(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();
    oamr_arm_status_t l = stowed;

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    /* an old session: rejected, the arm evidence is dropped, the permit goes */
    oamr_base_permit_begin(&r.p);
    feed_wheels(&r, 0.0f, 0.0f, MS(1020));
    oamr_base_permit_arms(&r.p, 6u, 1000u, true, &l, &l, OAMR_POSE_STOWED, MS(1020));
    oamr_base_permit_evaluate(&r.p, MS(1020));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_STATUS_MISSING);
    CHECK(r.p.rej_n == 1u && r.p.rej_why[0] == OAMR_REJ_WRONG_SESSION);
    /* the current session again: accepted, granted at once (the base is still stopped) */
    feed_wheels(&r, 0.0f, 0.0f, MS(1040));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1040));
    oamr_base_permit_evaluate(&r.p, MS(1040));
    CHECK(r.p.permit);
    /* a duplicate and an out-of-order sequence are rejected and drop the evidence */
    oamr_base_permit_begin(&r.p);
    oamr_base_permit_arms(&r.p, 7u, r.aseq, true, &l, &l, OAMR_POSE_STOWED, MS(1060));
    CHECK(r.p.rej_n == 1u && r.p.rej_why[0] == OAMR_REJ_DUPLICATE);
    feed_wheels(&r, 0.0f, 0.0f, MS(1060));
    oamr_base_permit_evaluate(&r.p, MS(1060));
    CHECK(!r.p.permit);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1080));
    feed_wheels(&r, 0.0f, 0.0f, MS(1080));
    oamr_base_permit_evaluate(&r.p, MS(1080));
    CHECK(r.p.permit);
    oamr_base_permit_begin(&r.p);
    oamr_base_permit_arms(&r.p, 7u, 1u, true, &l, &l, OAMR_POSE_STOWED, MS(1100));
    CHECK(r.p.rej_n == 1u && r.p.rej_why[0] == OAMR_REJ_OUT_OF_ORDER);
    /* a source without a session rejects everything */
    oamr_base_permit_source_session(&r.p, OAMR_SRC_ARMS, 0u);
    oamr_base_permit_begin(&r.p);
    oamr_base_permit_arms(&r.p, 0u, 5000u, true, &l, &l, OAMR_POSE_STOWED, MS(1120));
    CHECK(r.p.rej_n == 1u && r.p.rej_why[0] == OAMR_REJ_WRONG_SESSION);
}

static void test_base_fault_and_link(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    oamr_base_permit_base_fault(&r.p, true);
    feed_wheels(&r, 0.0f, 0.0f, MS(1020));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1020));
    oamr_base_permit_evaluate(&r.p, MS(1020));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BASE_FAULT && r.p.stop_request);
    CHECK(r.p.base_stopped);
    oamr_base_permit_base_fault(&r.p, false);
    oamr_base_permit_ctl017_link(&r.p, false);
    feed_wheels(&r, 0.0f, 0.0f, MS(1040));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1040));
    oamr_base_permit_evaluate(&r.p, MS(1040));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_CTL017_LINK_LOST);
}

static void test_boot_forgets_everything(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    oamr_base_permit_boot(&r.p);
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BOOT && !r.p.ctl_link_ok);
    oamr_base_permit_evaluate(&r.p, MS(1020));
    CHECK(!r.p.permit); /* no session, no sample: nothing carries over */
    CHECK(r.p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID);
}

static void test_configuration_must_be_complete(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg;

    cfg = board_cfg();
    cfg.configured = false;
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_NOT_CONFIGURED);
    cfg = board_cfg();
    cfg.stop_wheel_max = 0.0f; /* no criterion at all */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_NOT_CONFIGURED);
    cfg = board_cfg();
    cfg.stop_hold_us = 0u; /* no hold time: no qualification */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_NOT_CONFIGURED);
    cfg = board_cfg();
    cfg.stop_v_max = 0.01f; /* a half-configured v / w criterion is an error, not "off" */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_NOT_CONFIGURED);
    cfg = board_cfg();
    cfg.arm_stale_us = 0u;
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit);
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(1000)) == OAMR_PERMIT_NOT_CONFIGURED);
}

static void test_both_criteria_must_hold_when_both_are_configured(void)
{
    rig_t r;
    oamr_base_permit_cfg_t cfg = board_cfg();

    cfg.stop_v_max = 0.01f;
    cfg.stop_w_max = 0.02f;
    cfg.track_m = 0.5f;
    cfg.stop_wheel_max = 0.5f; /* looser than v / w: the v / w limits decide */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    feed_wheels(&r, 0.011f, 0.011f, MS(1020)); /* v = 0.011 >= 0.01 */
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1020));
    oamr_base_permit_evaluate(&r.p, MS(1020));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_MOVING);
}

int main(void)
{
    RUN(test_grant_needs_the_hold_time_and_fresh_stowed_arms);
    RUN(test_the_hold_is_exact_to_the_microsecond);
    RUN(test_each_wheel_is_judged_on_its_own);
    RUN(test_motion_restarts_the_hold);
    RUN(test_invalid_or_stale_feedback_is_not_stopped);
    RUN(test_only_stowed_is_a_permitted_pose);
    RUN(test_arm_motion_and_fault);
    RUN(test_arm_freshness_missing_and_stale);
    RUN(test_session_and_sequence_rules);
    RUN(test_base_fault_and_link);
    RUN(test_boot_forgets_everything);
    RUN(test_configuration_must_be_complete);
    RUN(test_both_criteria_must_hold_when_both_are_configured);
    return TEST_END();
}

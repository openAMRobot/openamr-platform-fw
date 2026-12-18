/* SPDX-License-Identifier: MIT */
/* The base permit producer (firmware/safety/src/base_permit.c): the cases of the H723 phase 3 on top of the #84 vectors.
 * The producer takes its stop evidence from the one base_stopped rule of the board; here the evidence is made from wheel samples by the
 * test harness (wheel_stop_harness.h), which carries the v / w and per-wheel criteria and the hold of the model of #84. */
#include "test_harness.h"

#include "oamr/base_permit.h"
#include "wheel_stop_harness.h"

#include <math.h>
#include <string.h>

#define MS(x) ((uint64_t)(x) * 1000u)
#define HOLD_US 500000u
#define WHEEL_STALE_US 100000u
#define ARM_STALE_US 200000u
#define WHEEL_MAX 0.1f /* the unit of the samples here is arbitrary: the limit is what counts */

typedef struct {
    oamr_base_permit_cfg_t c;
    wheel_stop_cfg_t w;
} tcfg_t;

static tcfg_t board_cfg(void)
{
    tcfg_t t;

    memset(&t, 0, sizeof(t));
    t.c.configured = true;
    t.w.stop_wheel_max = WHEEL_MAX;
    t.w.stop_hold_us = HOLD_US;
    t.w.wheel_stale_us = WHEEL_STALE_US;
    t.c.arm_stale_us = ARM_STALE_US;
    return t;
}

static const oamr_arm_status_t stowed = {OAMR_POSE_STOWED, false, false};

typedef struct {
    oamr_base_permit_t p;
    wheel_stop_t ws;
    uint32_t seq;
    uint32_t aseq;
} rig_t;

static void rig_init(rig_t *r, const tcfg_t *cfg)
{
    oamr_base_permit_cfg_t c = cfg->c;

    memset(r, 0, sizeof(*r));
    c.configured = c.configured && wheel_stop_configured(&cfg->w); /* a half-configured criterion is a configuration error */
    oamr_base_permit_init(&r->p, &c);
    wheel_stop_init(&r->ws, &cfg->w);
    wheel_stop_session(&r->ws, 0u, 1u);
    wheel_stop_session(&r->ws, 1u, 1u);
    oamr_base_permit_source_session(&r->p, OAMR_SRC_ARMS, 7u);
    oamr_base_permit_ctl017_link(&r->p, true);
}

static void rig_eval(rig_t *r, uint64_t now)
{
    oamr_base_permit_base_stop(&r->p, wheel_stop_evidence(&r->ws, now));
    oamr_base_permit_evaluate(&r->p, now);
}

static void feed_wheels(rig_t *r, float vl, float vr, uint64_t now)
{
    r->seq++;
    (void)wheel_stop_wheel(&r->ws, 0u, 1u, r->seq, true, vl, now);
    (void)wheel_stop_wheel(&r->ws, 1u, 1u, r->seq, true, vr, now);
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
        rig_eval(r, t);
        if (r->p.permit && first == 0u) {
            first = t;
        }
    }
    return first;
}

static void test_grant_needs_the_hold_time_and_fresh_stowed_arms(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();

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
    tcfg_t cfg = board_cfg();

    cfg.w.wheel_stale_us = 1000000u;
    cfg.c.arm_stale_us = 1000000u;
    rig_init(&r, &cfg);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, 0u);
    feed_wheels(&r, 0.0f, 0.0f, 0u);
    rig_eval(&r, 0u);
    CHECK(r.p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED);
    rig_eval(&r, HOLD_US - 1u);
    CHECK(!r.p.permit);
    CHECK(r.p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED);
    CHECK(!r.p.base_stopped);
    rig_eval(&r, HOLD_US);
    CHECK(r.p.permit);
}

static void test_each_wheel_is_judged_on_its_own(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();
    float below = WHEEL_MAX * 0.99f;

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    /* just below the limit on both wheels, in opposite directions: both wheels are below 1 unit, the base is "stopped" by this rule */
    oamr_base_permit_begin(&r.p);
    feed_wheels(&r, below, -below, MS(1020));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1020));
    rig_eval(&r, MS(1020));
    CHECK(r.p.permit);
    /* the limit itself is "moving" (>=), on either wheel and in either direction */
    feed_wheels(&r, WHEEL_MAX, 0.0f, MS(1040));
    rig_eval(&r, MS(1040));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BASE_MOVING);
    CHECK(r.p.stop_request); /* a permit that went from true to false */
    feed_wheels(&r, 0.0f, -WHEEL_MAX, MS(1060));
    rig_eval(&r, MS(1060));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_MOVING);
    CHECK(!r.p.stop_request);
    /* NaN is moving */
    feed_wheels(&r, NAN, 0.0f, MS(1080));
    rig_eval(&r, MS(1080));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_MOVING);
}

static void test_motion_restarts_the_hold(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();
    uint64_t t;

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(600));
    CHECK(r.p.permit);
    feed_wheels(&r, 1.0f, 1.0f, MS(620));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(620));
    rig_eval(&r, MS(620));
    CHECK(!r.p.permit);
    for (t = MS(640); t < MS(640) + HOLD_US; t += MS(20)) {
        feed_wheels(&r, 0.0f, 0.0f, t);
        feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, t);
        rig_eval(&r, t);
        CHECK(!r.p.permit); /* 480 ms of standstill is not 500 ms */
    }
    feed_wheels(&r, 0.0f, 0.0f, t);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, t);
    rig_eval(&r, t);
    CHECK(r.p.permit);
}

static void test_invalid_or_stale_feedback_is_not_stopped(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    /* stale: no new wheel sample for more than the stale time */
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1100));
    rig_eval(&r, MS(1000) + WHEEL_STALE_US);
    CHECK(r.p.permit); /* exactly at the limit: still fresh */
    rig_eval(&r, MS(1000) + WHEEL_STALE_US + 1u);
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID);
    CHECK(!r.p.base_stopped);
    /* a wheel sample marked invalid restarts the qualification */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    oamr_base_permit_begin(&r.p);
    r.seq++;
    CHECK(wheel_stop_wheel(&r.ws, 0u, 1u, r.seq, false, 0.0f, MS(1020)) == (int)OAMR_REJ_INVALID);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1020));
    rig_eval(&r, MS(1020));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID);
    feed_wheels(&r, 0.0f, 0.0f, MS(1040));
    rig_eval(&r, MS(1040));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED); /* the hold starts again */
}

static void test_only_stowed_is_a_permitted_pose(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();
    oamr_pose_t poses[3] = {OAMR_POSE_CARRY, OAMR_POSE_OTHER, OAMR_POSE_UNKNOWN};
    unsigned i;

    for (i = 0u; i < 3u; i++) {
        oamr_arm_status_t bad = {poses[i], false, false};

        rig_init(&r, &cfg);
        (void)run_good(&r, MS(1000));
        CHECK(r.p.permit);
        feed_wheels(&r, 0.0f, 0.0f, MS(1020));
        feed_arms(&r, bad, stowed, OAMR_POSE_STOWED, MS(1020));
        rig_eval(&r, MS(1020));
        CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_POSE_UNSAFE);
        feed_arms(&r, stowed, bad, OAMR_POSE_STOWED, MS(1040));
        feed_wheels(&r, 0.0f, 0.0f, MS(1040));
        rig_eval(&r, MS(1040));
        CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_POSE_UNSAFE);
        feed_arms(&r, stowed, stowed, poses[i], MS(1060)); /* the combined pose counts as well */
        feed_wheels(&r, 0.0f, 0.0f, MS(1060));
        rig_eval(&r, MS(1060));
        CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_POSE_UNSAFE);
        CHECK(r.p.base_stopped); /* the base itself is still qualified as stopped */
    }
}

static void test_arm_motion_and_fault(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();
    oamr_arm_status_t moving = {OAMR_POSE_STOWED, true, false};
    oamr_arm_status_t faulted = {OAMR_POSE_STOWED, false, true};
    oamr_arm_status_t both = {OAMR_POSE_STOWED, true, true};

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    feed_wheels(&r, 0.0f, 0.0f, MS(1020));
    feed_arms(&r, stowed, moving, OAMR_POSE_STOWED, MS(1020));
    rig_eval(&r, MS(1020));
    CHECK(r.p.reason == OAMR_PERMIT_ARM_MOTION_ACTIVE);
    feed_wheels(&r, 0.0f, 0.0f, MS(1040));
    feed_arms(&r, faulted, stowed, OAMR_POSE_STOWED, MS(1040));
    rig_eval(&r, MS(1040));
    CHECK(r.p.reason == OAMR_PERMIT_ARM_CONTROLLER_FAULT);
    feed_wheels(&r, 0.0f, 0.0f, MS(1060));
    feed_arms(&r, both, stowed, OAMR_POSE_STOWED, MS(1060));
    rig_eval(&r, MS(1060));
    CHECK(r.p.reason == OAMR_PERMIT_ARM_CONTROLLER_FAULT); /* a fault is named before motion */
}

static void test_arm_freshness_missing_and_stale(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();
    uint64_t t;

    rig_init(&r, &cfg);
    for (t = 0u; t <= MS(1000); t += MS(20)) {
        feed_wheels(&r, 0.0f, 0.0f, t); /* no ArmStatus at all */
        rig_eval(&r, t);
    }
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_STATUS_MISSING);
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(1000)) == OAMR_PERMIT_ARM_STATUS_MISSING);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1000));
    feed_wheels(&r, 0.0f, 0.0f, MS(1000));
    rig_eval(&r, MS(1000));
    CHECK(r.p.permit);
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(1000) + ARM_STALE_US) == OAMR_PERMIT_OK);
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(1000) + ARM_STALE_US + 1u) == OAMR_PERMIT_ARM_STATUS_STALE);
    feed_wheels(&r, 0.0f, 0.0f, MS(1000) + ARM_STALE_US + 1u);
    rig_eval(&r, MS(1000) + ARM_STALE_US + 1u);
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_STATUS_STALE);
    CHECK(r.p.stop_request);
    /* a receipt time in the future is not fresh */
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(900)) == OAMR_PERMIT_ARM_STATUS_STALE);
}

static void test_session_and_sequence_rules(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();
    oamr_arm_status_t l = stowed;

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    /* an old session: rejected, the arm evidence is dropped, the permit goes */
    oamr_base_permit_begin(&r.p);
    feed_wheels(&r, 0.0f, 0.0f, MS(1020));
    oamr_base_permit_arms(&r.p, 6u, 1000u, true, &l, &l, OAMR_POSE_STOWED, MS(1020));
    rig_eval(&r, MS(1020));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_ARM_STATUS_MISSING);
    CHECK(r.p.rej_n == 1u && r.p.rej_why[0] == OAMR_REJ_WRONG_SESSION);
    /* the current session again: accepted, granted at once (the base is still stopped) */
    feed_wheels(&r, 0.0f, 0.0f, MS(1040));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1040));
    rig_eval(&r, MS(1040));
    CHECK(r.p.permit);
    /* a duplicate and an out-of-order sequence are rejected and drop the evidence */
    oamr_base_permit_begin(&r.p);
    oamr_base_permit_arms(&r.p, 7u, r.aseq, true, &l, &l, OAMR_POSE_STOWED, MS(1060));
    CHECK(r.p.rej_n == 1u && r.p.rej_why[0] == OAMR_REJ_DUPLICATE);
    feed_wheels(&r, 0.0f, 0.0f, MS(1060));
    rig_eval(&r, MS(1060));
    CHECK(!r.p.permit);
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1080));
    feed_wheels(&r, 0.0f, 0.0f, MS(1080));
    rig_eval(&r, MS(1080));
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
    tcfg_t cfg = board_cfg();

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    oamr_base_permit_base_fault(&r.p, true);
    feed_wheels(&r, 0.0f, 0.0f, MS(1020));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1020));
    rig_eval(&r, MS(1020));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BASE_FAULT && r.p.stop_request);
    CHECK(r.p.base_stopped);
    oamr_base_permit_base_fault(&r.p, false);
    oamr_base_permit_ctl017_link(&r.p, false);
    feed_wheels(&r, 0.0f, 0.0f, MS(1040));
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1040));
    rig_eval(&r, MS(1040));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_CTL017_LINK_LOST);
}

static void test_boot_forgets_everything(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();

    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    oamr_base_permit_boot(&r.p);
    wheel_stop_boot(&r.ws);
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BOOT && !r.p.ctl_link_ok);
    rig_eval(&r, MS(1020));
    CHECK(!r.p.permit); /* no session, no sample: nothing carries over */
    CHECK(r.p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID);
}

static void test_configuration_must_be_complete(void)
{
    rig_t r;
    tcfg_t cfg;

    cfg = board_cfg();
    cfg.c.configured = false;
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_NOT_CONFIGURED);
    cfg = board_cfg();
    cfg.w.stop_wheel_max = 0.0f; /* no criterion at all */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_NOT_CONFIGURED);
    cfg = board_cfg();
    cfg.w.stop_hold_us = 0u; /* no hold time: no qualification */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_NOT_CONFIGURED);
    cfg = board_cfg();
    cfg.w.stop_v_max = 0.01f; /* a half-configured v / w criterion is an error, not "off" */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_NOT_CONFIGURED);
    cfg = board_cfg();
    cfg.c.arm_stale_us = 0u;
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(!r.p.permit);
    CHECK(oamr_base_permit_arm_reason(&r.p, MS(1000)) == OAMR_PERMIT_NOT_CONFIGURED);
}

static void test_both_criteria_must_hold_when_both_are_configured(void)
{
    rig_t r;
    tcfg_t cfg = board_cfg();

    cfg.w.stop_v_max = 0.01f;
    cfg.w.stop_w_max = 0.02f;
    cfg.w.track_m = 0.5f;
    cfg.w.stop_wheel_max = 0.5f; /* looser than v / w: the v / w limits decide */
    rig_init(&r, &cfg);
    (void)run_good(&r, MS(1000));
    CHECK(r.p.permit);
    feed_wheels(&r, 0.011f, 0.011f, MS(1020)); /* v = 0.011 >= 0.01 */
    feed_arms(&r, stowed, stowed, OAMR_POSE_STOWED, MS(1020));
    rig_eval(&r, MS(1020));
    CHECK(r.p.reason == OAMR_PERMIT_BASE_MOVING);
}

/* The producer takes the stop evidence of the one base_stopped rule: each evidence has its reason, nothing else decides. */
static void test_the_stop_evidence_decides_the_base_part(void)
{
    oamr_base_permit_t p;
    oamr_base_permit_cfg_t cfg;
    uint64_t t = MS(1000);

    memset(&cfg, 0, sizeof(cfg));
    cfg.configured = true;
    cfg.arm_stale_us = ARM_STALE_US;
    oamr_base_permit_init(&p, &cfg);
    oamr_base_permit_source_session(&p, OAMR_SRC_ARMS, 7u);
    oamr_base_permit_ctl017_link(&p, true);
    oamr_base_permit_begin(&p);
    oamr_base_permit_arms(&p, 7u, 1u, true, &stowed, &stowed, OAMR_POSE_STOWED, t);
    /* no evidence given yet: unknown is never stopped */
    oamr_base_permit_evaluate(&p, t);
    CHECK(!p.permit && p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID && !p.base_stopped);
    oamr_base_permit_base_stop(&p, OAMR_STOP_EVIDENCE_MOVING);
    oamr_base_permit_evaluate(&p, t);
    CHECK(!p.permit && p.reason == OAMR_PERMIT_BASE_MOVING && !p.base_stopped);
    oamr_base_permit_base_stop(&p, OAMR_STOP_EVIDENCE_NOT_QUALIFIED);
    oamr_base_permit_evaluate(&p, t);
    CHECK(!p.permit && p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED && !p.base_stopped);
    oamr_base_permit_base_stop(&p, OAMR_STOP_EVIDENCE_STOPPED);
    oamr_base_permit_evaluate(&p, t);
    CHECK(p.permit && p.reason == OAMR_PERMIT_OK && p.base_stopped);
    /* the evidence stays until the next one; a value that is not one of the four is unknown */
    oamr_base_permit_evaluate(&p, t + MS(10));
    CHECK(p.permit);
    oamr_base_permit_base_stop(&p, (oamr_base_stop_evidence_t)77);
    oamr_base_permit_evaluate(&p, t + MS(20));
    CHECK(!p.permit && p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID && p.stop_request);
    /* stopped with arms that are not STOWED: base_stopped is still true (it is the base's own state) */
    oamr_base_permit_base_stop(&p, OAMR_STOP_EVIDENCE_STOPPED);
    oamr_base_permit_evaluate(&p, t + MS(30));
    CHECK(p.permit);
    oamr_base_permit_evaluate(&p, t + MS(30) + ARM_STALE_US + 1u);
    CHECK(!p.permit && p.reason == OAMR_PERMIT_ARM_STATUS_STALE && p.base_stopped);
    /* not configured: nothing is granted whatever the evidence says, and base_stopped is not claimed */
    cfg.configured = false;
    oamr_base_permit_init(&p, &cfg);
    oamr_base_permit_base_stop(&p, OAMR_STOP_EVIDENCE_STOPPED);
    oamr_base_permit_evaluate(&p, t);
    CHECK(!p.permit && p.reason == OAMR_PERMIT_NOT_CONFIGURED && !p.base_stopped);
    /* a boot forgets the evidence */
    cfg.configured = true;
    oamr_base_permit_init(&p, &cfg);
    oamr_base_permit_base_stop(&p, OAMR_STOP_EVIDENCE_STOPPED);
    oamr_base_permit_boot(&p);
    oamr_base_permit_evaluate(&p, t);
    CHECK(p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID);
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
    RUN(test_the_stop_evidence_decides_the_base_part);
    return TEST_END();
}

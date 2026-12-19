/* SPDX-License-Identifier: MIT */
/* The lift permit orchestration (firmware/lift_link/src/lift_permit.c): the grant conditions, each withdrawal with its reason code, boot and reset,
 * the ArmStatus host interface, the bench profile, and the permit frame that the link puts on the wire. */
#include "test_harness.h"

#include "oamr/lift_permit.h"
#include "wheel_stop_harness.h"

#include <math.h>
#include <string.h>

#define MS(x) ((uint64_t)(x) * 1000u)
#define HOLD_US 500000u
#define WHEEL_STALE_US 100000u
#define ARM_STALE_US 200000u
#define UNKNOWN_HOLD_US 1000000u
#define SESSION 42u
#define LIMIT 0.10471975f /* 1 rpm in rad/s */

typedef struct {
    bool valid;
    float speed;
    uint64_t age_us;
} wheel_t;

/* The rig stands in for the board: it turns wheel feedback into the stop evidence with the harness of the model of #84 (the firmware's own
 * rule is firmware/base_status, board_base_stopped(), tested in tests/host/base_status). */
typedef struct {
    oamr_lift_permit_t p;
    wheel_stop_t ws;
    wheel_t left;
    wheel_t right;
    uint32_t wseq;
    oamr_arm_status_if_t arms;
    oamr_lift_inputs_t in;
    uint64_t now;
    uint32_t sequence;
    uint64_t left_rx;
    uint64_t right_rx;
} rig_t;

static oamr_lift_permit_cfg_t cfg(bool bench)
{
    oamr_lift_permit_cfg_t c;

    memset(&c, 0, sizeof(c));
    c.permit.configured = true;
    c.permit.arm_stale_us = ARM_STALE_US;
    c.unknown_hold_us = UNKNOWN_HOLD_US;
    c.bench_no_arms = bench;
    return c;
}

static void rig_wheels(rig_t *r)
{
    wheel_stop_cfg_t w;

    memset(&w, 0, sizeof(w));
    w.stop_wheel_max = LIMIT;
    w.stop_hold_us = HOLD_US;
    w.wheel_stale_us = WHEEL_STALE_US;
    wheel_stop_init(&r->ws, &w);
    wheel_stop_session(&r->ws, 0u, 1u);
    wheel_stop_session(&r->ws, 1u, 1u);
    r->left.valid = true;
    r->right.valid = true;
}

static void submit_wheel(rig_t *r, unsigned side, const wheel_t *w, uint64_t now_us)
{
    bool ok = w->valid && isfinite(w->speed) && w->age_us <= now_us;

    r->wseq++;
    (void)wheel_stop_wheel(&r->ws, side, 1u, r->wseq, ok, ok ? w->speed : 0.0f, ok ? (now_us - w->age_us) : now_us);
}

static void report(oamr_arm_report_t *r, uint32_t pose, uint32_t sequence)
{
    r->identity = 1u;
    r->session = SESSION;
    r->sequence = sequence;
    r->pose_class = pose;
    r->motion_state = OAMR_ARM_MOTION_IDLE;
    r->health = OAMR_ARM_HEALTH_OK;
    r->validity = OAMR_ARM_REPORT_VALID;
}

/* A new ArmStatus message with both arms stowed and idle: the adapter writes the payload, then the next EVEN generation (update_counter, lift_permit.h). */
static void arm_message(rig_t *r)
{
    r->sequence++;
    r->arms.session_current = SESSION;
    report(&r->arms.left, (uint32_t)OAMR_POSE_STOWED, r->sequence);
    report(&r->arms.right, (uint32_t)OAMR_POSE_STOWED, r->sequence);
    r->arms.bimanual_pose = (uint32_t)OAMR_POSE_STOWED;
    r->arms.update_counter += 2u;
}

static void rig_init(rig_t *r, bool bench)
{
    oamr_lift_permit_cfg_t c = cfg(bench);

    memset(r, 0, sizeof(*r));
    r->now = MS(100);
    oamr_lift_permit_init(&r->p, &c, r->now);
    r->in.base_health_ok = true;
    r->in.link_alive = true;
    rig_wheels(r);
    r->in.arms = &r->arms;
    r->left_rx = r->now;
    r->right_rx = r->now;
}

/* The board's part of a pass: the wheel feedback of the rig becomes the stop evidence, then the permit is updated. */
static void rig_update(rig_t *r)
{
    submit_wheel(r, 0u, &r->left, r->now);
    submit_wheel(r, 1u, &r->right, r->now);
    r->in.base_stop = wheel_stop_evidence(&r->ws, r->now);
    oamr_lift_permit_update(&r->p, &r->in);
}

/* One 20 ms pass. fresh_wheels: a new wheel sample arrived in this pass; fresh_arms: a new ArmStatus message did. */
static void step(rig_t *r, bool fresh_wheels, bool fresh_arms)
{
    r->now += MS(20);
    if (fresh_wheels) {
        r->left_rx = r->now;
        r->right_rx = r->now;
    }
    if (fresh_arms) {
        arm_message(r);
    }
    r->in.now_us = r->now;
    r->left.age_us = r->now - r->left_rx;
    r->right.age_us = r->now - r->right_rx;
    rig_update(r);
}

static void run(rig_t *r, uint64_t duration_us, bool fresh_wheels, bool fresh_arms)
{
    uint64_t end = r->now + duration_us;

    while (r->now < end) {
        step(r, fresh_wheels, fresh_arms);
    }
}

/* Stopped and stowed from the first pass, long enough for the grant and for the UNKNOWN report window to be over. */
static void granted(rig_t *r)
{
    rig_init(r, false);
    run(r, UNKNOWN_HOLD_US + MS(100), true, true);
}

static void test_boot_denies_with_unknown_and_nothing_carries_over(void)
{
    rig_t r;

    rig_init(&r, false);
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BOOT && r.p.wire_reason == OAMR_LIFT_REASON_UNKNOWN);
    /* complete evidence appears, the hold time has not passed: denied, still reported UNKNOWN during the first second */
    run(&r, MS(100), true, true);
    CHECK(!r.p.permit);
    CHECK(r.p.wire_reason == OAMR_LIFT_REASON_UNKNOWN);
    CHECK(r.p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED);
    run(&r, HOLD_US, true, true);
    CHECK(r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_NONE && r.p.base_stopped);
}

static void test_the_unknown_report_is_only_a_report(void)
{
    rig_t r;

    rig_init(&r, false);
    run(&r, MS(200), false, false); /* nothing at all: the wheel samples of start-up are older than their limit */
    CHECK(!r.p.permit && r.p.reason == OAMR_PERMIT_BASE_FEEDBACK_INVALID && r.p.wire_reason == OAMR_LIFT_REASON_UNKNOWN);
    run(&r, UNKNOWN_HOLD_US, false, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID);
    /* a grant inside the unknown window is a grant: the window delays nothing */
    rig_init(&r, false);
    run(&r, HOLD_US + MS(40), true, true);
    CHECK(r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_NONE);
}

static void test_every_condition_is_needed_for_a_grant(void)
{
    rig_t r;

    /* no ArmStatus */
    rig_init(&r, false);
    run(&r, MS(2000), true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_MISSING);
    /* no wheel feedback */
    rig_init(&r, false);
    r.left.valid = false;
    r.right.valid = false;
    run(&r, MS(2000), true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID);
    /* one wheel invalid */
    rig_init(&r, false);
    r.right.valid = false;
    run(&r, MS(2000), true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID);
    /* base health not ok */
    rig_init(&r, false);
    r.in.base_health_ok = false;
    run(&r, MS(2000), true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FAULT);
    /* blocking fault */
    rig_init(&r, false);
    r.in.blocking_fault = true;
    run(&r, MS(2000), true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FAULT);
    /* link not alive */
    rig_init(&r, false);
    r.in.link_alive = false;
    run(&r, MS(2000), true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_CTL017_LINK_LOST);
    /* all of them */
    granted(&r);
    CHECK(r.p.permit);
}

static void test_wheel_motion_withdraws_at_once_and_the_hold_starts_again(void)
{
    rig_t r;

    granted(&r);
    CHECK(r.p.permit);
    r.left.speed = LIMIT; /* at the limit */
    step(&r, true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_MOVING && !r.p.base_stopped);
    CHECK(r.p.core.stop_request);
    r.left.speed = 0.0f;
    run(&r, HOLD_US - MS(40), true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_MOVING); /* not stopped for 500 ms yet */
    run(&r, MS(60), true, true);
    CHECK(r.p.permit);
}

static void test_stale_or_invalid_wheel_feedback_withdraws_at_once(void)
{
    rig_t r;

    granted(&r);
    r.right.valid = false;
    step(&r, true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID);
    granted(&r);
    run(&r, WHEEL_STALE_US + MS(20), false, true); /* no new wheel sample: the age grows */
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID);
    granted(&r);
    r.left.age_us = UINT64_MAX; /* "never" */
    r.left.valid = true;
    r.left_rx = 0u;
    r.now += MS(20);
    r.in.now_us = r.now;
    r.left.age_us = UINT64_MAX;
    rig_update(&r);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID);
}

static void test_stale_arm_status_withdraws_at_the_limit(void)
{
    rig_t r;

    granted(&r);
    CHECK(r.p.permit);
    run(&r, ARM_STALE_US - MS(20), true, false);
    CHECK(r.p.permit); /* the last message is ARM_STALE_US - 20 ms old plus the pass that ran: still within the limit */
    step(&r, true, false);
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_STALE);
    CHECK(r.p.interlock_state == OAMR_INTERLOCK_DENY_ARM_STATUS_STALE);
}

static void test_re_reading_the_same_arm_message_never_refreshes_it(void)
{
    rig_t r;

    granted(&r);
    /* the struct is read every pass, the counter does not change: the local receipt time stays where it was */
    run(&r, ARM_STALE_US + MS(40), true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_STALE);
    CHECK(r.p.arm_messages >= 1u);
}

static void test_an_arm_leaving_stowed_motion_or_a_fault_withdraws_at_once(void)
{
    rig_t r;

    granted(&r);
    arm_message(&r);
    r.arms.left.pose_class = (uint32_t)OAMR_POSE_CARRY;
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_POSE_UNSAFE);
    granted(&r);
    arm_message(&r);
    r.arms.right.pose_class = 99u; /* an unknown encoding is not STOWED */
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_POSE_UNSAFE);
    granted(&r);
    arm_message(&r);
    r.arms.bimanual_pose = (uint32_t)OAMR_POSE_OTHER;
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_POSE_UNSAFE);
    granted(&r);
    arm_message(&r);
    r.arms.left.motion_state = 3u; /* any state that is not IDLE: trajectory, jog, motion, stopping */
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_MOTION_ACTIVE);
    granted(&r);
    arm_message(&r);
    r.arms.right.health = 2u;
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_CONTROLLER_FAULT);
    granted(&r);
    arm_message(&r);
    r.arms.left.validity = 0u; /* the report is marked invalid */
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_MISSING);
    CHECK(r.p.arm_rejected == 1u);
}

static void test_the_arm_returning_restores_the_flag_but_replays_nothing(void)
{
    rig_t r;

    granted(&r);
    arm_message(&r);
    r.arms.left.motion_state = 1u;
    step(&r, true, false);
    CHECK(!r.p.permit);
    step(&r, true, true); /* the next message says idle again: the base never stopped being stopped */
    CHECK(r.p.permit); /* tools/spec/model.py has no latch: complete evidence is a grant (the contract's "never restored automatically" is about motion) */
}

static void test_session_rules_of_the_arm_status(void)
{
    rig_t r;

    granted(&r);
    /* the adapter drops the session (0): everything is rejected from then on */
    r.arms.session_current = 0u;
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_MISSING);
    r.arms.update_counter += 2u;
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.arm_rejected == 1u);
    /* a new session: the old reports no longer match; the first report of the new session is accepted */
    granted(&r);
    r.arms.session_current = SESSION + 1u;
    step(&r, true, false);
    CHECK(!r.p.permit); /* the evidence of the old session is gone at once */
    CHECK(r.p.session_changes == 2u);
    arm_message(&r); /* its reports still carry the old session: rejected */
    r.arms.session_current = SESSION + 1u;
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.arm_rejected == 1u);
    {
        uint32_t n = r.arms.update_counter + 2u;

        report(&r.arms.left, (uint32_t)OAMR_POSE_STOWED, 1u);
        report(&r.arms.right, (uint32_t)OAMR_POSE_STOWED, 1u);
        r.arms.left.session = SESSION + 1u;
        r.arms.right.session = SESSION + 1u;
        r.arms.update_counter = n;
    }
    step(&r, true, false);
    CHECK(r.p.permit);
    /* an arm report whose sequence goes backwards is rejected */
    r.arms.left.sequence = 0u;
    r.arms.update_counter += 2u;
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.arm_rejected == 2u);
}

/* H8: a generation that is odd is a write in progress. It never refreshes the evidence, whatever the payload says, and the complete generation that follows does. */
static void test_an_odd_generation_is_a_write_in_progress_and_never_a_message(void)
{
    rig_t r;

    granted(&r);
    CHECK(r.p.permit && r.p.arm_messages > 0u);
    {
        uint32_t messages = r.p.arm_messages;
        uint32_t rejected = r.p.arm_rejected;
        uint32_t odd = r.arms.update_counter + 1u;

        /* the producer is in the middle of a message: new pose words are there, the generation is odd; the evidence must age out as if nothing came */
        r.sequence++;
        report(&r.arms.left, (uint32_t)OAMR_POSE_CARRY, r.sequence);
        report(&r.arms.right, (uint32_t)OAMR_POSE_STOWED, r.sequence);
        r.arms.update_counter = odd;
        run(&r, ARM_STALE_US + MS(40), true, false);
        CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_STALE);
        CHECK(r.p.arm_messages == messages && r.p.arm_rejected == rejected);
        /* the producer finishes: the next EVEN generation is one complete message (it says CARRY), accepted whole */
        r.arms.update_counter = odd + 1u;
        step(&r, true, false);
        CHECK(r.p.arm_messages == messages + 1u && !r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_POSE_UNSAFE);
    }
}

static void test_a_counter_already_set_at_boot_is_not_a_message(void)
{
    rig_t r;
    oamr_lift_permit_cfg_t c = cfg(false);

    memset(&r, 0, sizeof(r));
    r.now = MS(100);
    r.sequence = 5u;
    r.arms.update_counter = 76u; /* stale RAM */
    arm_message(&r);             /* leaves update_counter at 78 */
    oamr_lift_permit_init(&r.p, &c, r.now);
    r.in.base_health_ok = true;
    r.in.link_alive = true;
    rig_wheels(&r);
    r.in.arms = &r.arms;
    r.left_rx = r.now;
    run(&r, MS(2000), true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_MISSING && r.p.arm_messages == 0u);
    step(&r, true, true);
    run(&r, HOLD_US + MS(40), true, true);
    CHECK(r.p.permit);
}

static void test_link_loss_withdraws_at_once(void)
{
    rig_t r;

    granted(&r);
    r.in.link_alive = false;
    step(&r, true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_CTL017_LINK_LOST);
    r.in.link_alive = true;
    step(&r, true, true);
    CHECK(r.p.permit);
}

static void test_blocking_fault_and_health_withdraw_with_base_fault(void)
{
    rig_t r;

    granted(&r);
    r.in.blocking_fault = true;
    step(&r, true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FAULT);
    r.in.blocking_fault = false;
    r.in.base_health_ok = false;
    step(&r, true, true);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FAULT);
}

static void test_a_reset_denies_until_fresh_evidence(void)
{
    rig_t r;
    oamr_lift_permit_cfg_t c = cfg(false);

    granted(&r);
    CHECK(r.p.permit);
    /* the base controller resets: a new object, the evidence in RAM is whatever it was */
    oamr_lift_permit_init(&r.p, &c, r.now);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_UNKNOWN);
    r.left_rx = r.now;
    r.right_rx = r.now;
    run(&r, MS(2000), true, false); /* the old ArmStatus is in RAM, the counter does not move: not a message */
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_MISSING);
    run(&r, MS(20), true, true);
    run(&r, HOLD_US, true, true);
    CHECK(r.p.permit);
}

static void test_the_bench_profile_never_grants_the_permit_without_arms_evidence(void)
{
    rig_t r;

    rig_init(&r, true);
    run(&r, MS(5000), true, false);
    CHECK(!r.p.permit);
    CHECK(r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_MISSING); /* the default of the bench profile */
    CHECK(r.p.base_stopped);
    CHECK(r.p.interlock_state == OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS); /* the interlock skips the check */
    CHECK(oamr_lift_permit_wheel_command_allowed(&r.p, r.now));
    CHECK(r.p.interlock.bench_skips == 1u);
    /* with every other condition perfect, and a stale ArmStatus: still no permit */
    arm_message(&r);
    step(&r, true, true);
    run(&r, ARM_STALE_US + MS(40), true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_STALE);
    CHECK(oamr_lift_permit_wheel_command_allowed(&r.p, r.now));
    /* with fresh STOWED arms the bench profile judges the permit as always (and grants it: the evidence is there) */
    run(&r, HOLD_US + MS(40), true, true);
    CHECK(r.p.permit);
    /* an arm that is moving: no permit, the bench interlock still skips */
    arm_message(&r);
    r.arms.left.motion_state = 2u;
    step(&r, true, false);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_ARM_MOTION_ACTIVE);
    CHECK(oamr_lift_permit_wheel_command_allowed(&r.p, r.now));
}

static void test_the_motion_interlock_in_the_deploy_profile(void)
{
    rig_t r;

    rig_init(&r, false);
    run(&r, MS(100), true, false);
    CHECK(!oamr_lift_permit_wheel_command_allowed(&r.p, r.now)); /* missing */
    CHECK(r.p.interlock.last == OAMR_INTERLOCK_DENY_ARM_STATUS_MISSING);
    run(&r, MS(20), true, true);
    CHECK(oamr_lift_permit_wheel_command_allowed(&r.p, r.now)); /* fresh STOWED idle: allowed while the base is still moving or not yet qualified: the interlock is only about the arms */
    run(&r, ARM_STALE_US + MS(40), true, false);
    CHECK(!oamr_lift_permit_wheel_command_allowed(&r.p, r.now)); /* stale */
    CHECK(r.p.interlock.last == OAMR_INTERLOCK_DENY_ARM_STATUS_STALE);
    arm_message(&r);
    r.arms.right.pose_class = (uint32_t)OAMR_POSE_CARRY;
    step(&r, true, false);
    CHECK(!oamr_lift_permit_wheel_command_allowed(&r.p, r.now));
    CHECK(r.p.interlock.last == OAMR_INTERLOCK_DENY_ARM_POSE_UNSAFE);
    CHECK(r.p.interlock.bench_skips == 0u);
}

/* The permit decision on the wire: the permit and the link together, with a bus that records every frame. */
typedef struct {
    oamr_co_frame_t f[512];
    unsigned n;
} bus_t;

static bool bus_send(void *ctx, const oamr_co_frame_t *f)
{
    bus_t *b = (bus_t *)ctx;

    if (b->n >= 512u) {
        return false;
    }
    b->f[b->n++] = *f;
    return true;
}

static void test_the_wire_carries_the_decision_and_the_reason(void)
{
    rig_t r;
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    bool permit;
    uint16_t boot;
    uint16_t seq;
    uint8_t reason;

    memset(&b, 0, sizeof(b));
    memset(&c, 0, sizeof(c));
    c.node_id = 0x10u;
    c.base_node_id = 0x01u;
    c.permit_cob_id = 0x410u;
    c.permit_period_us = MS(50);
    c.hb_consumer_timeout_us = MS(300);
    c.hb_producer_period_us = MS(100);
    c.status_timeout_us = MS(300);
    c.nmt_retry_us = MS(100);
    c.tpdo1_gap_limit = 3u;
    c.tpdo1_resync_frames = 3u;
    c.boot_id = 0x1234u;
    c.send = bus_send;
    c.send_ctx = &b;
    rig_init(&r, false);
    CHECK(oamr_lift_link_init(&l, &c, r.now));
    /* pass 1: nothing known; the frames say "no permit, UNKNOWN" */
    r.in.link_alive = oamr_lift_link_alive(&l, r.now);
    CHECK(!r.in.link_alive);
    step(&r, true, true);
    oamr_lift_link_set_permit(&l, r.p.permit, r.p.wire_reason);
    oamr_lift_link_poll(&l, r.now);
    CHECK(b.n >= 1u);
    {
        unsigned i;
        const oamr_co_frame_t *f = NULL;

        for (i = 0u; i < b.n; i++) {
            if (b.f[i].id == 0x410u) {
                f = &b.f[i];
            }
        }
        CHECK(f != NULL);
        if (f != NULL) {
            CHECK(oamr_lift_permit_decode(f->data, f->dlc, &permit, &boot, &seq, &reason));
            CHECK(!permit && boot == 0x1234u && reason == (uint8_t)OAMR_LIFT_REASON_UNKNOWN);
        }
    }
    CHECK(l.permit_frames == 1u);
}

static void test_the_stop_evidence_from_the_shared_rule(void)
{
    /* feedback_valid, wheels_below, stopped */
    CHECK(oamr_lift_stop_evidence(false, false, false) == OAMR_STOP_EVIDENCE_UNKNOWN);
    CHECK(oamr_lift_stop_evidence(false, true, true) == OAMR_STOP_EVIDENCE_UNKNOWN); /* invalid feedback is never stopped, whatever else is claimed */
    CHECK(oamr_lift_stop_evidence(true, false, false) == OAMR_STOP_EVIDENCE_MOVING);
    CHECK(oamr_lift_stop_evidence(true, true, false) == OAMR_STOP_EVIDENCE_NOT_QUALIFIED);
    CHECK(oamr_lift_stop_evidence(true, true, true) == OAMR_STOP_EVIDENCE_STOPPED);
    CHECK(oamr_lift_stop_evidence(true, false, true) == OAMR_STOP_EVIDENCE_STOPPED);
}

/* /base/aux_status of a RUNNING producer: YES or NO (never UNKNOWN), the frame's reason byte, a max age that is never 0 (Evans, 18 Dec) */
static void test_the_aux_report_of_the_permit(void)
{
    rig_t r;
    oamr_lift_aux_t a;

    rig_init(&r, false);
    oamr_lift_permit_aux(&r.p, 200u, 200u, &a);
    CHECK(!a.permit && a.reason_code == (uint16_t)OAMR_LIFT_REASON_UNKNOWN && a.max_age_ms == 400u); /* at boot: NO with reason UNKNOWN, and an age that is not 0 */
    run(&r, MS(100), true, true);
    oamr_lift_permit_aux(&r.p, 200u, 200u, &a);
    CHECK(!a.permit && a.reason_code == (uint16_t)OAMR_LIFT_REASON_UNKNOWN); /* the first second masks the REASON of a denial: NO with reason 1 */
    CHECK(r.p.reason == OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED); /* the actual cause stays in the internal reason (the diagnostic record) */
    run(&r, UNKNOWN_HOLD_US, true, true);
    oamr_lift_permit_aux(&r.p, 200u, 200u, &a);
    CHECK(a.permit && a.reason_code == (uint16_t)OAMR_LIFT_REASON_NONE && a.max_age_ms == 400u);
    r.left.speed = LIMIT; /* one wheel at the limit */
    run(&r, MS(20), true, true);
    oamr_lift_permit_aux(&r.p, 200u, 200u, &a);
    CHECK(!a.permit && a.reason_code == (uint16_t)OAMR_LIFT_REASON_BASE_MOVING);
    r.left.speed = 0.0f;
    run(&r, HOLD_US + MS(40), true, true);
    arm_message(&r);
    r.arms.left.pose_class = (uint32_t)OAMR_POSE_CARRY;
    run(&r, MS(20), true, false);
    oamr_lift_permit_aux(&r.p, 150u, 250u, &a);
    CHECK(!a.permit && a.reason_code == (uint16_t)OAMR_LIFT_REASON_ARM_POSE_UNSAFE && a.max_age_ms == 400u);
}

/* The first second is only for reporting an UNKNOWN REASON on a denial. It is not a grace period or a mandatory wait: the flag is false at boot, a grant needs
 * fresh complete evidence, and with it the grant comes inside the first second, with the reason NONE and as YES in the aux report. Without evidence the flag stays
 * false after the window too, with the actual reason. */
static void test_the_first_second_is_not_a_grace_period_and_a_grant_is_not_delayed_by_it(void)
{
    rig_t r;
    oamr_lift_aux_t a;
    unsigned granted_ms = 0u;
    unsigned t;

    rig_init(&r, false);
    CHECK(!r.p.permit); /* the flag is false at boot */
    for (t = 20u; t <= 900u; t += 20u) {
        step(&r, true, true);
        if (r.p.permit && granted_ms == 0u) {
            granted_ms = t;
        }
        if (!r.p.permit) {
            oamr_lift_permit_aux(&r.p, 200u, 200u, &a);
            CHECK(!a.permit && a.reason_code == (uint16_t)OAMR_LIFT_REASON_UNKNOWN); /* masked: NO with reason 1 while the window runs */
        }
    }
    CHECK(granted_ms != 0u && granted_ms < 1000u);                 /* granted from fresh complete evidence inside the first second */
    CHECK(r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_NONE); /* and the reason of a grant is NONE, not UNKNOWN */
    oamr_lift_permit_aux(&r.p, 200u, 200u, &a);
    CHECK(a.permit && a.reason_code == 0u);
    /* without evidence: denied inside the window (reason 1) and after it (the actual reason), never granted */
    rig_init(&r, false);
    for (t = 20u; t <= 1400u; t += 20u) {
        step(&r, true, false);
        CHECK(!r.p.permit);
    }
    CHECK(r.p.wire_reason == OAMR_LIFT_REASON_ARM_STATUS_MISSING);
    oamr_lift_permit_aux(&r.p, 200u, 200u, &a);
    CHECK(!a.permit && a.reason_code == (uint16_t)OAMR_LIFT_REASON_ARM_STATUS_MISSING);
}

int main(void)
{
    RUN(test_boot_denies_with_unknown_and_nothing_carries_over);
    RUN(test_the_unknown_report_is_only_a_report);
    RUN(test_every_condition_is_needed_for_a_grant);
    RUN(test_the_stop_evidence_from_the_shared_rule);
    RUN(test_the_aux_report_of_the_permit);
    RUN(test_the_first_second_is_not_a_grace_period_and_a_grant_is_not_delayed_by_it);
    RUN(test_wheel_motion_withdraws_at_once_and_the_hold_starts_again);
    RUN(test_stale_or_invalid_wheel_feedback_withdraws_at_once);
    RUN(test_stale_arm_status_withdraws_at_the_limit);
    RUN(test_re_reading_the_same_arm_message_never_refreshes_it);
    RUN(test_an_arm_leaving_stowed_motion_or_a_fault_withdraws_at_once);
    RUN(test_the_arm_returning_restores_the_flag_but_replays_nothing);
    RUN(test_session_rules_of_the_arm_status);
    RUN(test_an_odd_generation_is_a_write_in_progress_and_never_a_message);
    RUN(test_a_counter_already_set_at_boot_is_not_a_message);
    RUN(test_link_loss_withdraws_at_once);
    RUN(test_blocking_fault_and_health_withdraw_with_base_fault);
    RUN(test_a_reset_denies_until_fresh_evidence);
    RUN(test_the_bench_profile_never_grants_the_permit_without_arms_evidence);
    RUN(test_the_motion_interlock_in_the_deploy_profile);
    RUN(test_the_wire_carries_the_decision_and_the_reason);
    return TEST_END();
}

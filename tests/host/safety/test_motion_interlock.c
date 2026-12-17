/* SPDX-License-Identifier: MIT */
/* The base motion interlock (firmware/safety/src/motion_interlock.c): wheel commands need fresh STOWED and idle ArmStatus. */
#include "test_harness.h"

#include "oamr/motion_interlock.h"

#include <string.h>

#define MS(x) ((uint64_t)(x) * 1000u)
#define ARM_STALE_US 200000u

static const oamr_arm_status_t stowed = {OAMR_POSE_STOWED, false, false};

static void evidence_init(oamr_base_permit_t *p)
{
    oamr_base_permit_cfg_t c;

    memset(&c, 0, sizeof(c));
    c.configured = true;
    c.stop_wheel_max = 0.1f;
    c.stop_hold_us = 500000u;
    c.wheel_stale_us = 100000u;
    c.arm_stale_us = ARM_STALE_US;
    oamr_base_permit_init(p, &c);
    oamr_base_permit_source_session(p, OAMR_SRC_ARMS, 3u);
}

static void arms(oamr_base_permit_t *p, uint32_t seq, oamr_arm_status_t l, oamr_arm_status_t r, oamr_pose_t bi, uint64_t now)
{
    oamr_base_permit_arms(p, 3u, seq, true, &l, &r, bi, now);
}

static void test_fresh_stowed_idle_arms_allow(void)
{
    oamr_base_permit_t p;
    oamr_motion_interlock_t il;

    evidence_init(&p);
    oamr_motion_interlock_init(&il, false);
    arms(&p, 1u, stowed, stowed, OAMR_POSE_STOWED, MS(100));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(100)) == OAMR_INTERLOCK_ALLOW);
    CHECK(oamr_motion_interlock_check(&il, &p, MS(100) + ARM_STALE_US) == OAMR_INTERLOCK_ALLOW);
    CHECK(il.allowed == 2u && il.denied == 0u && il.checks == 2u && il.bench_skips == 0u);
}

static void test_missing_arm_status_denies(void)
{
    oamr_base_permit_t p;
    oamr_motion_interlock_t il;

    evidence_init(&p);
    oamr_motion_interlock_init(&il, false);
    CHECK(oamr_motion_interlock_check(&il, &p, MS(100)) == OAMR_INTERLOCK_DENY_ARM_STATUS_MISSING);
    CHECK(oamr_motion_interlock_check(&il, NULL, MS(100)) == OAMR_INTERLOCK_DENY_NOT_CONFIGURED);
    CHECK(il.denied == 2u && il.allowed == 0u);
}

static void test_stale_arm_status_denies(void)
{
    oamr_base_permit_t p;
    oamr_motion_interlock_t il;

    evidence_init(&p);
    oamr_motion_interlock_init(&il, false);
    arms(&p, 1u, stowed, stowed, OAMR_POSE_STOWED, MS(100));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(100) + ARM_STALE_US + 1u) == OAMR_INTERLOCK_DENY_ARM_STATUS_STALE);
    /* fresh again with a new report; a re-read of the old one would not have refreshed it */
    arms(&p, 2u, stowed, stowed, OAMR_POSE_STOWED, MS(500));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(500)) == OAMR_INTERLOCK_ALLOW);
}

static void test_not_stowed_or_not_idle_or_not_healthy_denies(void)
{
    oamr_base_permit_t p;
    oamr_motion_interlock_t il;
    oamr_arm_status_t carry = {OAMR_POSE_CARRY, false, false};
    oamr_arm_status_t other = {OAMR_POSE_OTHER, false, false};
    oamr_arm_status_t unknown = {OAMR_POSE_UNKNOWN, false, false};
    oamr_arm_status_t moving = {OAMR_POSE_STOWED, true, false};
    oamr_arm_status_t fault = {OAMR_POSE_STOWED, false, true};

    evidence_init(&p);
    oamr_motion_interlock_init(&il, false);
    arms(&p, 1u, carry, stowed, OAMR_POSE_STOWED, MS(10));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(10)) == OAMR_INTERLOCK_DENY_ARM_POSE_UNSAFE); /* CARRY is not STOWED: OD-6 */
    arms(&p, 2u, stowed, other, OAMR_POSE_STOWED, MS(20));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(20)) == OAMR_INTERLOCK_DENY_ARM_POSE_UNSAFE);
    arms(&p, 3u, unknown, stowed, OAMR_POSE_STOWED, MS(30));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(30)) == OAMR_INTERLOCK_DENY_ARM_POSE_UNSAFE);
    arms(&p, 4u, stowed, stowed, OAMR_POSE_CARRY, MS(40));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(40)) == OAMR_INTERLOCK_DENY_ARM_POSE_UNSAFE);
    arms(&p, 5u, stowed, moving, OAMR_POSE_STOWED, MS(50));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(50)) == OAMR_INTERLOCK_DENY_ARM_MOTION_ACTIVE);
    arms(&p, 6u, fault, stowed, OAMR_POSE_STOWED, MS(60));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(60)) == OAMR_INTERLOCK_DENY_ARM_CONTROLLER_FAULT);
    CHECK(il.allowed == 0u && il.denied == 6u);
}

static void test_wrong_session_and_bad_sequence_deny(void)
{
    oamr_base_permit_t p;
    oamr_motion_interlock_t il;

    evidence_init(&p);
    oamr_motion_interlock_init(&il, false);
    arms(&p, 1u, stowed, stowed, OAMR_POSE_STOWED, MS(10));
    CHECK(oamr_interlock_allows(oamr_motion_interlock_check(&il, &p, MS(10))));
    oamr_base_permit_arms(&p, 2u, 2u, true, &stowed, &stowed, OAMR_POSE_STOWED, MS(20)); /* another session */
    CHECK(oamr_motion_interlock_check(&il, &p, MS(20)) == OAMR_INTERLOCK_DENY_ARM_STATUS_MISSING);
    arms(&p, 3u, stowed, stowed, OAMR_POSE_STOWED, MS(30));
    CHECK(oamr_interlock_allows(oamr_motion_interlock_check(&il, &p, MS(30))));
    arms(&p, 3u, stowed, stowed, OAMR_POSE_STOWED, MS(40)); /* duplicate */
    CHECK(!oamr_interlock_allows(oamr_motion_interlock_check(&il, &p, MS(40))));
}

static void test_bench_profile_skips_this_check_only(void)
{
    oamr_base_permit_t p;
    oamr_motion_interlock_t il;
    oamr_arm_status_t moving = {OAMR_POSE_OTHER, true, true};

    evidence_init(&p);
    oamr_motion_interlock_init(&il, true);
    /* no ArmStatus at all, then a stale one, then an unsafe one: the bench profile allows every time and counts each skip */
    CHECK(oamr_motion_interlock_check(&il, &p, MS(10)) == OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS);
    arms(&p, 1u, stowed, stowed, OAMR_POSE_STOWED, MS(10));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(10) + ARM_STALE_US + 1u) == OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS);
    arms(&p, 2u, moving, moving, OAMR_POSE_OTHER, MS(900));
    CHECK(oamr_motion_interlock_check(&il, &p, MS(900)) == OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS);
    CHECK(il.bench_skips == 3u && il.allowed == 3u && il.denied == 0u);
    /* the evidence the permit would use is untouched: the arm check still says what it says */
    CHECK(oamr_base_permit_arm_reason(&p, MS(900)) == OAMR_PERMIT_ARM_CONTROLLER_FAULT);
    CHECK(oamr_motion_interlock_peek(&il, &p, MS(900)) == OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS);
    CHECK(il.checks == 3u); /* peek does not count */
}

static void test_names(void)
{
    CHECK(strcmp(oamr_interlock_decision_name(OAMR_INTERLOCK_ALLOW), "ALLOW") == 0);
    CHECK(strcmp(oamr_interlock_decision_name(OAMR_INTERLOCK_DENY_ARM_STATUS_STALE), "DENY_ARM_STATUS_STALE") == 0);
    CHECK(strcmp(oamr_interlock_decision_name((oamr_interlock_decision_t)99), "INVALID") == 0);
}

int main(void)
{
    RUN(test_fresh_stowed_idle_arms_allow);
    RUN(test_missing_arm_status_denies);
    RUN(test_stale_arm_status_denies);
    RUN(test_not_stowed_or_not_idle_or_not_healthy_denies);
    RUN(test_wrong_session_and_bad_sequence_deny);
    RUN(test_bench_profile_skips_this_check_only);
    RUN(test_names);
    return TEST_END();
}

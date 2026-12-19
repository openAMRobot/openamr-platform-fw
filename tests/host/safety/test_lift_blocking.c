/* SPDX-License-Identifier: MIT */
/*
 * The set of base faults and inhibits that block the lift permit (firmware/lift_link/src/lift_blocking.c; independent firmware audit, 19 Dec spot-check). Each input
 * is tested ALONE, with every other grant condition true (the rig of the permit: stopped base, fresh STOWED idle arms, the link alive, health ok), and the permit is
 * withdrawn with BASE_FAULT and comes back when the input clears. Inputs that are NOT in the set do not block.
 */
#include "test_harness.h"

#include "oamr/lift_blocking.h"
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
#define LIMIT 0.10471975f

/* OAMR_DRIVE_INHIBIT_* of firmware/drive/include/oamr/drive_safety_hooks.h */
#define INHIBIT_CONFIG 0x0004u
#define INHIBIT_READBACK 0x0008u
#define INHIBIT_HEARTBEAT 0x0010u
#define INHIBIT_BUS 0x0020u
#define INHIBIT_FAULT 0x0040u
#define INHIBIT_FEEDBACK 0x0080u
#define INHIBIT_COMMAND 0x0100u

typedef struct {
    oamr_lift_permit_t p;
    wheel_stop_t ws;
    oamr_arm_status_if_t arms;
    oamr_lift_inputs_t in;
    uint64_t now;
    uint32_t wseq;
    uint32_t sequence;
} rig_t;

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

static void arm_message(rig_t *r)
{
    r->sequence++;
    r->arms.session_current = SESSION;
    report(&r->arms.left, (uint32_t)OAMR_POSE_STOWED, r->sequence);
    report(&r->arms.right, (uint32_t)OAMR_POSE_STOWED, r->sequence);
    r->arms.bimanual_pose = (uint32_t)OAMR_POSE_STOWED;
    r->arms.update_counter += 2u;
}

/* One 20 ms pass: stopped wheels with fresh feedback, a fresh STOWED message, the link alive, health ok, and the blocking input given by the caller. */
static void step(rig_t *r, const oamr_lift_blocking_in_t *b)
{
    r->now += MS(20);
    arm_message(r);
    r->wseq++;
    (void)wheel_stop_wheel(&r->ws, 0u, 1u, r->wseq, true, 0.0f, r->now);
    r->wseq++;
    (void)wheel_stop_wheel(&r->ws, 1u, 1u, r->wseq, true, 0.0f, r->now);
    r->in.now_us = r->now;
    r->in.base_stop = wheel_stop_evidence(&r->ws, r->now);
    r->in.blocking_fault = oamr_lift_blocking_causes(b) != 0u;
    oamr_lift_permit_update(&r->p, &r->in);
}

static oamr_lift_blocking_in_t none(void)
{
    oamr_lift_blocking_in_t b;

    memset(&b, 0, sizeof(b));
    b.motion_view_valid = true;
    return b;
}

/* Granted: nothing blocks, long enough for the hold time and the UNKNOWN report window. */
static void granted(rig_t *r)
{
    oamr_lift_permit_cfg_t c;
    wheel_stop_cfg_t w;
    oamr_lift_blocking_in_t b = none();
    uint64_t end;

    memset(r, 0, sizeof(*r));
    memset(&c, 0, sizeof(c));
    c.permit.configured = true;
    c.permit.arm_stale_us = ARM_STALE_US;
    c.unknown_hold_us = UNKNOWN_HOLD_US;
    r->now = MS(100);
    oamr_lift_permit_init(&r->p, &c, r->now);
    r->in.base_health_ok = true;
    r->in.link_alive = true;
    r->in.arms = &r->arms;
    memset(&w, 0, sizeof(w));
    w.stop_wheel_max = LIMIT;
    w.stop_hold_us = HOLD_US;
    w.wheel_stale_us = WHEEL_STALE_US;
    wheel_stop_init(&r->ws, &w);
    wheel_stop_session(&r->ws, 0u, 1u);
    wheel_stop_session(&r->ws, 1u, 1u);
    end = r->now + UNKNOWN_HOLD_US + MS(100);
    while (r->now < end) {
        step(r, &b);
    }
    CHECK(r->p.permit);
}

/* One input alone: the permit is withdrawn with BASE_FAULT within the pass, stays withdrawn while the input stays, and returns when it clears. */
static void one_input_blocks(oamr_lift_blocking_in_t blocked, uint32_t expect_bit)
{
    rig_t r;
    oamr_lift_blocking_in_t clear = none();
    unsigned i;

    granted(&r);
    CHECK(oamr_lift_blocking_causes(&blocked) == expect_bit);
    step(&r, &blocked);
    CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FAULT);
    for (i = 0u; i < 10u; ++i) {
        step(&r, &blocked);
        CHECK(!r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_BASE_FAULT);
    }
    step(&r, &clear);
    CHECK(r.p.permit && r.p.wire_reason == OAMR_LIFT_REASON_NONE);
}

static void test_the_drive_record_fault_blocks(void)
{
    oamr_lift_blocking_in_t b = none();

    b.drive_record_fault = true;
    one_input_blocks(b, OAMR_LIFT_BLOCK_DRIVE_RECORD);
}

static void test_the_y32_contacts_not_closed_block(void)
{
    oamr_lift_blocking_in_t b = none();

    b.y32_not_closed = true;
    one_input_blocks(b, OAMR_LIFT_BLOCK_Y32);
}

static void test_a_bus_off_lift_bus_blocks(void)
{
    oamr_lift_blocking_in_t b = none();

    b.lift_bus_off = true;
    one_input_blocks(b, OAMR_LIFT_BLOCK_LIFT_BUS_OFF);
}

static void test_the_fw6_inhibit_blocks_and_so_does_fw6_without_a_state(void)
{
    oamr_lift_blocking_in_t b = none();

    b.fw6_inhibit = true; /* board_bms_motion_inhibit() is true both for an active inhibit and for "no state yet" */
    one_input_blocks(b, OAMR_LIFT_BLOCK_FW6);
}

static void test_a_supervisor_fault_latch_blocks_after_the_live_fault_has_cleared(void)
{
    oamr_lift_blocking_in_t b = none();

    b.supervisor_latched = true; /* the drive fault is gone (drive_fault false): the latch or a fault reset in progress still blocks */
    CHECK(!b.drive_fault);
    one_input_blocks(b, OAMR_LIFT_BLOCK_SUPERVISOR);
}

static void test_current_drive_fault_evidence_blocks(void)
{
    oamr_lift_blocking_in_t b = none();

    b.drive_fault = true;
    one_input_blocks(b, OAMR_LIFT_BLOCK_DRIVE_FAULT);
}

static void test_a_motion_view_that_cannot_be_read_blocks(void)
{
    oamr_lift_blocking_in_t b = none();

    b.motion_view_valid = false; /* fail closed: the state read failed or the view is stale */
    one_input_blocks(b, OAMR_LIFT_BLOCK_MOTION_VIEW);
}

/* The eighth cause (Evans, 19 Dec): the host heartbeat observer of the current pass says the host is not alive (never seen, or older than its timeout). Alone, with every other
 * grant condition true: withdrawn with BASE_FAULT, held while it lasts, granted again when the host is back (the evidence is complete). The observer itself (a changed counter, the
 * 500 ms, never seen = not alive) is tested in tests/host/motion/test_host_if.c. */
static void test_a_lost_host_blocks_and_its_return_grants_again(void)
{
    oamr_lift_blocking_in_t b = none();

    b.host_lost = true;
    one_input_blocks(b, OAMR_LIFT_BLOCK_HOST);
}

static void test_the_host_cause_is_independent_of_the_other_seven(void)
{
    oamr_lift_blocking_in_t b = none();

    b.host_lost = true;
    b.fw6_inhibit = true;
    CHECK(oamr_lift_blocking_causes(&b) == (OAMR_LIFT_BLOCK_HOST | OAMR_LIFT_BLOCK_FW6));
    b.fw6_inhibit = false;
    b.motion_view_valid = false; /* an invalid view blocks by itself (and the host answer is then meaningless): both bits are reported */
    CHECK(oamr_lift_blocking_causes(&b) == (OAMR_LIFT_BLOCK_HOST | OAMR_LIFT_BLOCK_MOTION_VIEW));
    b = none();
    CHECK(oamr_lift_blocking_causes(&b) == 0u); /* a live host blocks nothing */
}

static void test_the_drive_fault_evidence_is_the_fault_inhibit_or_a_code_and_nothing_else(void)
{
    /* a statusword-only fault: the backend sets the fault inhibit bit, there is no EMCY and no fault code */
    CHECK(oamr_lift_drive_fault_evidence(INHIBIT_FAULT, 0u));
    /* an EMCY while the wheels are stopped sets the same bit */
    CHECK(oamr_lift_drive_fault_evidence(INHIBIT_FAULT | INHIBIT_COMMAND, 0u));
    /* a fault code with no bit */
    CHECK(oamr_lift_drive_fault_evidence(0u, 0x7500u));
    CHECK(!oamr_lift_drive_fault_evidence(0u, 0u));
    /* the other inhibits are not fault evidence: no command yet, the heartbeat, the read-back, the bus, the configuration, the feedback */
    CHECK(!oamr_lift_drive_fault_evidence(INHIBIT_COMMAND, 0u));
    CHECK(!oamr_lift_drive_fault_evidence(INHIBIT_HEARTBEAT | INHIBIT_READBACK | INHIBIT_BUS | INHIBIT_CONFIG | INHIBIT_FEEDBACK, 0u));
}

static void test_what_is_not_in_the_set_does_not_block(void)
{
    rig_t r;
    oamr_lift_blocking_in_t b = none();

    granted(&r);
    CHECK(oamr_lift_blocking_causes(&b) == 0u);
    /* base "not enabled", a stale wheel command (/cmd_vel), the operator heartbeat, a stopped supervisor and the node EMCY of the lift bus are not inputs of the set: nothing to give */
    step(&r, &b);
    CHECK(r.p.permit);
    CHECK(oamr_lift_blocking_causes(NULL) == OAMR_LIFT_BLOCK_MOTION_VIEW);
}

static void test_several_causes_are_all_reported(void)
{
    oamr_lift_blocking_in_t b = none();

    b.fw6_inhibit = true;
    b.drive_fault = true;
    b.supervisor_latched = true;
    CHECK(oamr_lift_blocking_causes(&b) == (OAMR_LIFT_BLOCK_FW6 | OAMR_LIFT_BLOCK_DRIVE_FAULT | OAMR_LIFT_BLOCK_SUPERVISOR));
}

int main(void)
{
    RUN(test_the_drive_record_fault_blocks);
    RUN(test_the_y32_contacts_not_closed_block);
    RUN(test_a_bus_off_lift_bus_blocks);
    RUN(test_the_fw6_inhibit_blocks_and_so_does_fw6_without_a_state);
    RUN(test_a_supervisor_fault_latch_blocks_after_the_live_fault_has_cleared);
    RUN(test_current_drive_fault_evidence_blocks);
    RUN(test_a_motion_view_that_cannot_be_read_blocks);
    RUN(test_a_lost_host_blocks_and_its_return_grants_again);
    RUN(test_the_host_cause_is_independent_of_the_other_seven);
    RUN(test_the_drive_fault_evidence_is_the_fault_inhibit_or_a_code_and_nothing_else);
    RUN(test_what_is_not_in_the_set_does_not_block);
    RUN(test_several_causes_are_all_reported);
    return TEST_END();
}

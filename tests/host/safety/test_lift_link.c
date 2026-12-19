/* SPDX-License-Identifier: MIT */
/* The CTL-017 lift link (firmware/lift_link/src/lift_link.c): frame layout, period, sequence, NMT, heartbeats, link-alive. */
#include "test_harness.h"

#include "oamr/lift_link.h"

#include <string.h>

#define MS(x) ((uint64_t)(x) * 1000u)
#define NODE 0x10u
#define BASE 0x01u
#define BOOT_ID 0xBEEFu

typedef struct {
    oamr_co_frame_t f[2048];
    uint64_t t[2048];
    unsigned n;
    bool accept;
    uint64_t now;
} bus_t;

static bool bus_send(void *ctx, const oamr_co_frame_t *f)
{
    bus_t *b = (bus_t *)ctx;

    if (!b->accept || b->n >= 2048u) {
        return false;
    }
    b->f[b->n] = *f;
    b->t[b->n] = b->now;
    b->n++;
    return true;
}

static oamr_lift_link_cfg_t cfg_for(bus_t *b)
{
    oamr_lift_link_cfg_t c;

    memset(&c, 0, sizeof(c));
    c.node_id = NODE;
    c.base_node_id = BASE;
    c.permit_cob_id = 0x410u;
    c.permit_period_us = MS(50);
    c.hb_consumer_timeout_us = MS(300);
    c.hb_producer_period_us = MS(100);
    c.status_timeout_us = MS(300);
    c.nmt_retry_us = MS(100);
    c.tpdo1_gap_limit = 3u;
    c.tpdo1_resync_frames = 3u;
    c.boot_id = BOOT_ID;
    c.send = bus_send;
    c.send_ctx = b;
    return c;
}

static void rx_hb(oamr_lift_link_t *l, uint8_t state, uint64_t t)
{
    oamr_co_frame_t f;

    memset(&f, 0, sizeof(f));
    f.id = 0x700u + NODE;
    f.dlc = 1u;
    f.data[0] = state;
    oamr_lift_link_on_frame(l, &f, t);
}

static void rx_tpdo1(oamr_lift_link_t *l, uint8_t counter, uint8_t cmd_result, uint64_t t)
{
    oamr_co_frame_t f;

    memset(&f, 0, sizeof(f));
    f.id = 0x180u + NODE;
    f.dlc = 8u;
    f.data[0] = 3u; /* IDLE */
    f.data[1] = 0x41u;
    f.data[2] = 0x34u;
    f.data[3] = 0x12u;
    f.data[4] = 0xFFu;
    f.data[5] = 9u;
    f.data[6] = cmd_result;
    f.data[7] = counter;
    oamr_lift_link_on_frame(l, &f, t);
}

/* Only these frames may ever leave the base controller on the lift bus: no RPDO1 or RPDO2 (the lift commands), no SDO. */
static bool only_allowed_frames(const bus_t *b)
{
    unsigned i;

    for (i = 0u; i < b->n; i++) {
        const oamr_co_frame_t *f = &b->f[i];

        if (f->id == 0x410u && f->dlc == 6u) {
            continue;
        }
        if (f->id == (0x700u + BASE) && f->dlc == 1u && (f->data[0] == 0u || f->data[0] == 5u)) {
            continue;
        }
        if (f->id == 0x000u && f->dlc == 2u && f->data[0] == 0x01u && f->data[1] == NODE) {
            continue;
        }
        return false;
    }
    return true;
}

static unsigned count_id(const bus_t *b, uint32_t id)
{
    unsigned i;
    unsigned n = 0u;

    for (i = 0u; i < b->n; i++) {
        n += (b->f[i].id == id) ? 1u : 0u;
    }
    return n;
}

static const oamr_co_frame_t *nth_with_id(const bus_t *b, uint32_t id, unsigned nth, uint64_t *t)
{
    unsigned i;

    for (i = 0u; i < b->n; i++) {
        if (b->f[i].id == id) {
            if (nth == 0u) {
                if (t != NULL) {
                    *t = b->t[i];
                }
                return &b->f[i];
            }
            nth--;
        }
    }
    return NULL;
}

static void test_frame_layout_is_little_endian_and_six_bytes(void)
{
    uint8_t d[OAMR_LIFT_PERMIT_LEN];
    bool permit;
    uint16_t boot;
    uint16_t seq;
    uint8_t reason;

    oamr_lift_permit_encode(d, true, 0xBEEFu, 0x0102u, OAMR_LIFT_REASON_ARM_MOTION_ACTIVE);
    CHECK(d[0] == 0x01u && d[1] == 0xEFu && d[2] == 0xBEu && d[3] == 0x02u && d[4] == 0x01u && d[5] == 7u);
    CHECK(oamr_lift_permit_decode(d, 6u, &permit, &boot, &seq, &reason));
    CHECK(permit && boot == 0xBEEFu && seq == 0x0102u && reason == 7u);
    oamr_lift_permit_encode(d, false, 1u, 0xFFFFu, OAMR_LIFT_REASON_NONE);
    CHECK(d[0] == 0u && d[1] == 1u && d[2] == 0u && d[3] == 0xFFu && d[4] == 0xFFu && d[5] == 0u);
    CHECK(!oamr_lift_permit_decode(d, 5u, &permit, &boot, &seq, &reason)); /* too short */
    CHECK(!oamr_lift_permit_decode(d, 7u, &permit, &boot, &seq, &reason)); /* too long */
    d[0] = 2u;
    CHECK(!oamr_lift_permit_decode(d, 6u, &permit, &boot, &seq, &reason) && !permit); /* any flag but 1 is no permit */
}

static void test_reason_codes_are_the_i8_table(void)
{
    CHECK((int)OAMR_LIFT_REASON_NONE == 0 && (int)OAMR_LIFT_REASON_UNKNOWN == 1 && (int)OAMR_LIFT_REASON_BASE_MOVING == 2);
    CHECK((int)OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID == 3 && (int)OAMR_LIFT_REASON_ARM_STATUS_MISSING == 4);
    CHECK((int)OAMR_LIFT_REASON_ARM_STATUS_STALE == 5 && (int)OAMR_LIFT_REASON_ARM_POSE_UNSAFE == 6);
    CHECK((int)OAMR_LIFT_REASON_ARM_MOTION_ACTIVE == 7 && (int)OAMR_LIFT_REASON_ARM_CONTROLLER_FAULT == 8);
    CHECK((int)OAMR_LIFT_REASON_BASE_FAULT == 9 && (int)OAMR_LIFT_REASON_CTL017_LINK_LOST == 10 && (int)OAMR_LIFT_REASON_COUNT == 11);
    CHECK(strcmp(oamr_lift_reason_name(OAMR_LIFT_REASON_CTL017_LINK_LOST), "CTL017_LINK_LOST") == 0);
    CHECK(strcmp(oamr_lift_reason_name((oamr_lift_reason_t)11), "INVALID") == 0);
}

static void test_internal_reasons_map_to_the_wire_codes(void)
{
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_OK, false) == OAMR_LIFT_REASON_NONE);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_OK, true) == OAMR_LIFT_REASON_NONE); /* a grant is never "unknown" */
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_BOOT, false) == OAMR_LIFT_REASON_UNKNOWN);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_NOT_CONFIGURED, false) == OAMR_LIFT_REASON_UNKNOWN);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_BASE_FEEDBACK_INVALID, false) == OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_BASE_MOVING, false) == OAMR_LIFT_REASON_BASE_MOVING);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED, false) == OAMR_LIFT_REASON_BASE_MOVING);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_ARM_STATUS_MISSING, false) == OAMR_LIFT_REASON_ARM_STATUS_MISSING);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_ARM_STATUS_STALE, false) == OAMR_LIFT_REASON_ARM_STATUS_STALE);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_ARM_CONTROLLER_FAULT, false) == OAMR_LIFT_REASON_ARM_CONTROLLER_FAULT);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_ARM_MOTION_ACTIVE, false) == OAMR_LIFT_REASON_ARM_MOTION_ACTIVE);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_ARM_POSE_UNSAFE, false) == OAMR_LIFT_REASON_ARM_POSE_UNSAFE);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_BASE_FAULT, false) == OAMR_LIFT_REASON_BASE_FAULT);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_CTL017_LINK_LOST, false) == OAMR_LIFT_REASON_CTL017_LINK_LOST);
    CHECK(oamr_lift_reason_from_permit(OAMR_PERMIT_CTL017_LINK_LOST, true) == OAMR_LIFT_REASON_UNKNOWN);
    CHECK(oamr_lift_reason_from_permit((oamr_permit_reason_t)99, false) == OAMR_LIFT_REASON_UNKNOWN);
}

static void test_init_refuses_a_bad_configuration(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    c = cfg_for(&b);
    c.node_id = 0u;
    CHECK(!oamr_lift_link_init(&l, &c, 0u));
    c = cfg_for(&b);
    c.base_node_id = c.node_id;
    CHECK(!oamr_lift_link_init(&l, &c, 0u));
    c = cfg_for(&b);
    c.permit_cob_id = 0x80u; /* SYNC / EMCY range */
    CHECK(!oamr_lift_link_init(&l, &c, 0u));
    c = cfg_for(&b);
    c.permit_period_us = 0u;
    CHECK(!oamr_lift_link_init(&l, &c, 0u));
    c = cfg_for(&b);
    c.hb_consumer_timeout_us = 0u;
    CHECK(!oamr_lift_link_init(&l, &c, 0u));
    c = cfg_for(&b);
    c.send = NULL;
    CHECK(!oamr_lift_link_init(&l, &c, 0u));
    /* an inert link sends nothing and is never alive */
    oamr_lift_link_poll(&l, MS(100));
    CHECK(!oamr_lift_link_alive(&l, MS(100)));
    CHECK(b.n == 0u);
}

static void test_permit_frames_every_50_ms_with_counting_sequence_and_boot_id(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    unsigned i;
    uint64_t t;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    for (t = 0u; t <= MS(1000); t += MS(1)) {
        b.now = t;
        oamr_lift_link_poll(&l, t);
    }
    CHECK(count_id(&b, 0x410u) == 21u); /* t = 0, 50, ... 1000 ms */
    for (i = 0u; i < 21u; i++) {
        uint64_t ft = 0u;
        const oamr_co_frame_t *f = nth_with_id(&b, 0x410u, i, &ft);
        bool permit = true;
        uint16_t boot = 0u;
        uint16_t seq = 0u;
        uint8_t reason = 0u;

        CHECK(f != NULL);
        if (f == NULL) {
            return;
        }
        CHECK(oamr_lift_permit_decode(f->data, f->dlc, &permit, &boot, &seq, &reason));
        CHECK(!permit); /* denied at boot */
        CHECK(reason == (uint8_t)OAMR_LIFT_REASON_UNKNOWN);
        CHECK(boot == BOOT_ID);
        CHECK(seq == (uint16_t)(i + 1u));
        CHECK(ft == MS(50) * i);
    }
    CHECK(only_allowed_frames(&b));
    CHECK(l.permit_frames == 21u && l.permit_tx_failed == 0u);
}

static void test_a_late_poll_does_not_make_the_schedule_drift(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    uint64_t t0 = 0u;
    uint64_t t1 = 0u;
    uint64_t t2 = 0u;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    b.now = 0u;
    oamr_lift_link_poll(&l, 0u);
    b.now = MS(53); /* 3 ms late */
    oamr_lift_link_poll(&l, MS(53));
    b.now = MS(100); /* back on the 50 ms grid */
    oamr_lift_link_poll(&l, MS(100));
    CHECK(nth_with_id(&b, 0x410u, 0, &t0) != NULL && nth_with_id(&b, 0x410u, 1, &t1) != NULL && nth_with_id(&b, 0x410u, 2, &t2) != NULL);
    CHECK(t0 == 0u && t1 == MS(53) && t2 == MS(100));
    /* a poll after a long stall sends one frame, not a burst */
    b.now = MS(1000);
    oamr_lift_link_poll(&l, MS(1000));
    oamr_lift_link_poll(&l, MS(1000));
    CHECK(count_id(&b, 0x410u) == 4u);
}

static void test_a_refused_frame_is_retried_and_the_sequence_is_not_used_up(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    const oamr_co_frame_t *f;
    uint16_t seq = 0u;
    bool permit;
    uint16_t boot;
    uint8_t reason;

    memset(&b, 0, sizeof(b));
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    b.accept = false;
    b.now = 0u;
    oamr_lift_link_poll(&l, 0u);
    oamr_lift_link_poll(&l, MS(1));
    CHECK(b.n == 0u && l.permit_tx_failed == 2u && l.seq == 0u);
    b.accept = true;
    b.now = MS(2);
    oamr_lift_link_poll(&l, MS(2));
    f = nth_with_id(&b, 0x410u, 0, NULL);
    CHECK(f != NULL);
    if (f != NULL) {
        CHECK(oamr_lift_permit_decode(f->data, f->dlc, &permit, &boot, &seq, &reason) && seq == 1u);
    }
}

static void test_sequence_wraps_from_65535_to_0(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    const oamr_co_frame_t *f;
    bool permit;
    uint16_t boot;
    uint16_t seq = 1234u;
    uint8_t reason;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    l.seq = 0xFFFFu;
    oamr_lift_link_poll(&l, 0u);
    f = nth_with_id(&b, 0x410u, 0, NULL);
    CHECK(f != NULL);
    if (f != NULL) {
        CHECK(oamr_lift_permit_decode(f->data, f->dlc, &permit, &boot, &seq, &reason) && seq == 0u);
    }
}

static void test_a_withdrawal_is_sent_at_once_and_a_grant_waits_for_the_period(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    uint64_t t;
    uint64_t ft = 0u;
    const oamr_co_frame_t *f;
    bool permit = false;
    uint16_t boot;
    uint16_t seq;
    uint8_t reason = 0u;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    for (t = 0u; t < MS(120); t += MS(1)) { /* frames at 0, 50, 100 */
        b.now = t;
        if (t == MS(60)) {
            oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE);
        }
        oamr_lift_link_poll(&l, t);
    }
    CHECK(count_id(&b, 0x410u) == 3u);
    f = nth_with_id(&b, 0x410u, 2, &ft); /* the frame at 100 ms carries the grant, not the one at 60 ms */
    CHECK(f != NULL && ft == MS(100));
    if (f != NULL) {
        CHECK(oamr_lift_permit_decode(f->data, f->dlc, &permit, &boot, &seq, &reason) && permit && reason == 0u);
    }
    /* withdrawn at 130 ms: a frame in the same poll, then the grid restarts 50 ms after it */
    b.now = MS(130);
    oamr_lift_link_set_permit(&l, false, OAMR_LIFT_REASON_BASE_MOVING);
    oamr_lift_link_poll(&l, MS(130));
    CHECK(count_id(&b, 0x410u) == 4u);
    f = nth_with_id(&b, 0x410u, 3, &ft);
    CHECK(f != NULL && ft == MS(130));
    if (f != NULL) {
        CHECK(oamr_lift_permit_decode(f->data, f->dlc, &permit, &boot, &seq, &reason) && !permit && reason == 2u && seq == 4u);
    }
    for (t = MS(131); t < MS(181); t += MS(1)) {
        b.now = t;
        oamr_lift_link_poll(&l, t);
    }
    CHECK(count_id(&b, 0x410u) == 5u);
    CHECK(nth_with_id(&b, 0x410u, 4, &ft) != NULL && ft == MS(180));
    CHECK(l.permit_withdraw_frames == 1u && l.grants == 1u && l.withdrawals == 1u);
    CHECK(l.permit_withdraw_transmitted == 1u && !l.deny_inflight); /* the plain send has no delivery report: acceptance is taken for transmission (host models only) */
}

static void test_a_withdrawal_that_the_bus_refuses_is_retried_on_the_next_poll(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    const oamr_co_frame_t *f;
    bool permit = true;
    uint16_t boot;
    uint16_t seq;
    uint8_t reason;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE);
    b.now = 0u;
    oamr_lift_link_poll(&l, 0u);
    b.now = MS(10);
    oamr_lift_link_set_permit(&l, false, OAMR_LIFT_REASON_ARM_STATUS_STALE);
    b.accept = false;
    oamr_lift_link_poll(&l, MS(10));
    CHECK(count_id(&b, 0x410u) == 1u);
    b.accept = true;
    b.now = MS(11);
    oamr_lift_link_poll(&l, MS(11));
    CHECK(count_id(&b, 0x410u) == 2u);
    f = nth_with_id(&b, 0x410u, 1, NULL);
    CHECK(f != NULL);
    if (f != NULL) {
        CHECK(oamr_lift_permit_decode(f->data, f->dlc, &permit, &boot, &seq, &reason) && !permit && reason == 5u);
    }
}

/* The permit frames on the bus, in order: (flag, reason, sequence, time). */
static unsigned permit_frame(const bus_t *b, unsigned nth, bool *permit, uint8_t *reason, uint16_t *seq, uint64_t *t)
{
    const oamr_co_frame_t *f = nth_with_id(b, 0x410u, nth, t);
    uint16_t boot;

    if (f == NULL) {
        return 0u;
    }
    return oamr_lift_permit_decode(f->data, f->dlc, permit, &boot, seq, reason) ? 1u : 0u;
}

/* H3 of the independent firmware audit, 18 Dec: the controller refuses the withdrawal, the evidence recovers before the retry: the first frame that is
 * accepted afterwards must still be the DENY with the reason of the withdrawal; only a later frame may grant. */
static void test_a_refused_withdrawal_is_still_a_deny_when_the_evidence_recovers_before_the_retry(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    bool permit = false;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    uint64_t t = 0u;
    uint64_t now;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE);
    oamr_lift_link_poll(&l, 0u); /* frame 1: the grant */
    CHECK(count_id(&b, 0x410u) == 1u && permit_frame(&b, 0u, &permit, &reason, &seq, &t) && permit && seq == 1u);
    b.now = MS(10);
    oamr_lift_link_set_permit(&l, false, OAMR_LIFT_REASON_ARM_STATUS_STALE);
    b.accept = false;
    oamr_lift_link_poll(&l, MS(10));
    CHECK(count_id(&b, 0x410u) == 1u && l.permit_tx_failed == 1u && l.deny_pending);
    /* the evidence is back before the retry: the live flag is 1 again */
    oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE);
    CHECK(l.flag && l.deny_pending && l.deny_reason == (uint8_t)OAMR_LIFT_REASON_ARM_STATUS_STALE);
    oamr_lift_link_poll(&l, MS(11)); /* still refused */
    CHECK(count_id(&b, 0x410u) == 1u && l.permit_tx_failed == 2u && l.permit_withdraw_frames == 0u);
    b.accept = true;
    b.now = MS(12);
    oamr_lift_link_poll(&l, MS(12));
    CHECK(count_id(&b, 0x410u) == 2u);
    CHECK(permit_frame(&b, 1u, &permit, &reason, &seq, &t));
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_ARM_STATUS_STALE && seq == 2u && t == MS(12)); /* the first accepted frame after the refusal is the deny */
    CHECK(l.permit_withdraw_frames == 1u && !l.deny_pending && l.withdrawals == 1u && l.grants == 2u);
    /* nothing else until the grid (12 + 50 ms), then the live flag, which is the grant */
    for (now = MS(13); now < MS(62); now += MS(1)) {
        b.now = now;
        oamr_lift_link_poll(&l, now);
    }
    CHECK(count_id(&b, 0x410u) == 2u);
    b.now = MS(62);
    oamr_lift_link_poll(&l, MS(62));
    CHECK(count_id(&b, 0x410u) == 3u && permit_frame(&b, 2u, &permit, &reason, &seq, &t) && permit && reason == 0u && seq == 3u);
    CHECK(l.permit_withdraw_frames == 1u); /* a grant is never counted as a withdrawal */
}

/* The same with a periodic grant that the controller refused just before the withdrawal: that grant must not go out after it, nor instead of it. */
static void test_a_refused_periodic_grant_cannot_follow_or_replace_a_withdrawal(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    bool permit = true;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    uint64_t t = 0u;
    unsigned grants_on_bus = 0u;
    unsigned i;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE);
    oamr_lift_link_poll(&l, 0u);
    b.accept = false;
    b.now = MS(50);
    oamr_lift_link_poll(&l, MS(50)); /* the periodic grant is refused and is retried at every poll */
    b.now = MS(52);
    oamr_lift_link_poll(&l, MS(52));
    CHECK(count_id(&b, 0x410u) == 1u && l.permit_tx_failed == 2u);
    oamr_lift_link_set_permit(&l, false, OAMR_LIFT_REASON_BASE_MOVING);
    oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE); /* the loss was only for one pass */
    oamr_lift_link_poll(&l, MS(53));
    b.accept = true;
    b.now = MS(54);
    oamr_lift_link_poll(&l, MS(54));
    CHECK(count_id(&b, 0x410u) == 2u);
    CHECK(permit_frame(&b, 1u, &permit, &reason, &seq, &t) && !permit && reason == (uint8_t)OAMR_LIFT_REASON_BASE_MOVING && seq == 2u);
    /* afterwards the live flag decides: one grant, after the grid restarted at the deny */
    for (i = 0u; i < 3u; i++) {
        b.now = MS(55) + MS(50) * i;
        oamr_lift_link_poll(&l, b.now);
    }
    for (i = 0u; i < b.n; i++) {
        grants_on_bus += (b.f[i].id == 0x410u && b.f[i].data[0] == 1u) ? 1u : 0u;
    }
    CHECK(grants_on_bus >= 2u); /* the first frame of the test and the later ones; none of them between the refusal and the deny */
    CHECK(permit_frame(&b, 2u, &permit, &reason, &seq, &t) && permit && t >= MS(54) + MS(50));
}

/* Several withdrawals and recoveries while the controller refuses: one deny is delivered, with the reason of the latest withdrawal, and it is first. */
static void test_flapping_evidence_while_the_bus_refuses_delivers_one_deny_first(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    bool permit = true;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    uint64_t t = 0u;
    unsigned k;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE);
    oamr_lift_link_poll(&l, 0u);
    b.accept = false;
    for (k = 0u; k < 4u; k++) {
        b.now = MS(5) + MS(2) * k;
        oamr_lift_link_set_permit(&l, false, (k == 3u) ? OAMR_LIFT_REASON_ARM_POSE_UNSAFE : OAMR_LIFT_REASON_BASE_MOVING);
        oamr_lift_link_poll(&l, b.now);
        oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE);
        oamr_lift_link_poll(&l, b.now + MS(1));
    }
    CHECK(count_id(&b, 0x410u) == 1u && l.withdrawals == 4u && l.permit_withdraw_frames == 0u);
    b.accept = true;
    b.now = MS(20);
    oamr_lift_link_poll(&l, MS(20));
    CHECK(count_id(&b, 0x410u) == 2u && permit_frame(&b, 1u, &permit, &reason, &seq, &t));
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_ARM_POSE_UNSAFE && seq == 2u);
    CHECK(l.permit_withdraw_frames == 1u && !l.deny_pending);
}

/* 0 is only for a grant: a denial that arrives with the reason NONE is sent as UNKNOWN, as a withdrawal and as a periodic frame. */
static void test_a_denial_never_carries_the_reason_zero(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    bool permit = true;
    uint8_t reason = 7u;
    uint16_t seq = 0u;
    uint64_t t = 0u;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    oamr_lift_link_set_permit(&l, false, OAMR_LIFT_REASON_NONE);
    oamr_lift_link_poll(&l, 0u); /* a periodic frame with a denial */
    CHECK(permit_frame(&b, 0u, &permit, &reason, &seq, &t) && !permit && reason == (uint8_t)OAMR_LIFT_REASON_UNKNOWN);
    oamr_lift_link_set_permit(&l, true, OAMR_LIFT_REASON_NONE);
    oamr_lift_link_set_permit(&l, false, OAMR_LIFT_REASON_NONE); /* a withdrawal with NONE */
    oamr_lift_link_poll(&l, MS(10));
    CHECK(permit_frame(&b, 1u, &permit, &reason, &seq, &t) && !permit && reason == (uint8_t)OAMR_LIFT_REASON_UNKNOWN);
}

static void test_heartbeat_producer_bootup_then_operational(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    uint64_t t;
    uint64_t ft = 0u;
    const oamr_co_frame_t *f;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    for (t = 0u; t <= MS(350); t += MS(1)) {
        b.now = t;
        oamr_lift_link_poll(&l, t);
    }
    CHECK(count_id(&b, 0x701u) == 4u); /* 0, 100, 200, 300 ms */
    f = nth_with_id(&b, 0x701u, 0, NULL);
    CHECK(f != NULL && f->dlc == 1u && f->data[0] == 0x00u); /* boot-up */
    f = nth_with_id(&b, 0x701u, 3, &ft);
    CHECK(f != NULL && f->dlc == 1u && f->data[0] == 0x05u && ft == MS(300));
    CHECK(only_allowed_frames(&b));
}

static void test_nmt_start_only_for_a_node_that_is_heard_and_not_operational(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    uint64_t t;
    uint64_t ft = 0u;
    const oamr_co_frame_t *f;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    for (t = 0u; t < MS(250); t += MS(1)) { /* nobody on the bus: nothing is started */
        b.now = t;
        oamr_lift_link_poll(&l, t);
    }
    CHECK(count_id(&b, 0x000u) == 0u && l.nmt_starts == 0u);
    /* the node boots (0x00) at 250 ms and sits in pre-operational (0x7F) every 100 ms */
    for (t = MS(250); t < MS(700); t += MS(1)) {
        b.now = t;
        if (t == MS(250)) {
            rx_hb(&l, 0x00u, t);
        } else if (t == MS(350) || t == MS(450) || t == MS(550)) {
            rx_hb(&l, 0x7Fu, t);
        } else if (t == MS(650)) {
            rx_hb(&l, 0x05u, t);
        }
        oamr_lift_link_poll(&l, t);
    }
    CHECK(count_id(&b, 0x000u) == 4u); /* at 250, 350, 450, 550: every retry period while it is not operational */
    f = nth_with_id(&b, 0x000u, 0, &ft);
    CHECK(f != NULL && f->dlc == 2u && f->data[0] == 0x01u && f->data[1] == NODE && ft == MS(250));
    CHECK(nth_with_id(&b, 0x000u, 3, &ft) != NULL && ft == MS(550));
    CHECK(only_allowed_frames(&b)); /* an NMT start for node 0x10 is the only 0x000 frame */
}

static void test_link_alive_needs_heartbeat_operational_and_status_in_sequence(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    CHECK(!oamr_lift_link_alive(&l, MS(10)));
    rx_hb(&l, 0x05u, MS(10));
    CHECK(!oamr_lift_link_alive(&l, MS(10))); /* a heartbeat is not a status */
    rx_tpdo1(&l, 0u, 0xFFu, MS(20));
    rx_tpdo1(&l, 1u, 0xFFu, MS(30));
    CHECK(!oamr_lift_link_alive(&l, MS(30))); /* 2 of the 3 frames in sequence */
    rx_tpdo1(&l, 2u, 0xFFu, MS(40));
    CHECK(oamr_lift_link_alive(&l, MS(40)));
    CHECK(l.status.state == 3u && l.status.position == 0x1234u && l.status.last_seq == 9u && l.status.cmd_result == 0xFFu);
    /* a node that is not operational is not alive, whatever else arrives */
    rx_hb(&l, 0x7Fu, MS(50));
    CHECK(!oamr_lift_link_alive(&l, MS(50)));
    rx_hb(&l, 0x05u, MS(60));
    CHECK(!oamr_lift_link_alive(&l, MS(60))); /* the status counter starts again after a state change */
    rx_tpdo1(&l, 0u, 0xFFu, MS(70));
    rx_tpdo1(&l, 1u, 0xFFu, MS(80));
    rx_tpdo1(&l, 2u, 0xFFu, MS(90));
    CHECK(oamr_lift_link_alive(&l, MS(90)));
}

static void test_heartbeat_timeout_and_status_timeout_are_separate(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    c.status_timeout_us = MS(120); /* a different number from the heartbeat's 300 ms: they are not one timeout */
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    rx_hb(&l, 0x05u, 0u);
    rx_tpdo1(&l, 0u, 0xFFu, 0u);
    rx_tpdo1(&l, 1u, 0xFFu, MS(10));
    rx_tpdo1(&l, 2u, 0xFFu, MS(20));
    CHECK(oamr_lift_link_alive(&l, MS(20)));
    rx_hb(&l, 0x05u, MS(100)); /* heartbeats keep coming, the status does not */
    CHECK(oamr_lift_link_alive(&l, MS(140))); /* 120 ms after the last status: still within its timeout */
    CHECK(!oamr_lift_link_alive(&l, MS(141)));
    /* the other way round: statuses keep coming, the heartbeat stops */
    rx_hb(&l, 0x05u, MS(200));
    rx_tpdo1(&l, 3u, 0xFFu, MS(200));
    CHECK(oamr_lift_link_alive(&l, MS(200)));
    rx_tpdo1(&l, 4u, 0xFFu, MS(400));
    rx_tpdo1(&l, 5u, 0xFFu, MS(499));
    CHECK(oamr_lift_link_alive(&l, MS(499)));
    rx_tpdo1(&l, 6u, 0xFFu, MS(501));
    CHECK(!oamr_lift_link_alive(&l, MS(501))); /* 301 ms after the last heartbeat */
}

static void test_status_counter_gap_rules(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    uint8_t n;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    rx_hb(&l, 0x05u, 0u);
    for (n = 250u; n != 3u; n++) { /* the counter wraps 255 to 0 */
        rx_tpdo1(&l, n, 0xFFu, MS(10));
    }
    CHECK(oamr_lift_link_alive(&l, MS(10)) && l.tpdo1_gaps == 0u);
    /* 3 frames missing: within the gap limit */
    rx_tpdo1(&l, 7u, 0xFFu, MS(20)); /* last was 2; 3 4 5 6 are missing: gap 4 */
    CHECK(!oamr_lift_link_alive(&l, MS(20)));
    CHECK(l.tpdo1_gaps == 1u && l.tpdo1_losses == 1u);
    rx_tpdo1(&l, 8u, 0xFFu, MS(30));
    CHECK(!oamr_lift_link_alive(&l, MS(30)));
    rx_tpdo1(&l, 9u, 0xFFu, MS(40)); /* 3 frames in sequence: the status is trusted again */
    CHECK(oamr_lift_link_alive(&l, MS(40)));
    rx_tpdo1(&l, 13u, 0xFFu, MS(50)); /* 10, 11, 12 missing: gap 3, tolerated */
    CHECK(oamr_lift_link_alive(&l, MS(50)) && l.tpdo1_gaps == 2u && l.tpdo1_losses == 1u);
    rx_tpdo1(&l, 13u, 0xFFu, MS(60)); /* a repeat of the counter is not a new frame in sequence */
    CHECK(!oamr_lift_link_alive(&l, MS(60)));
}

static void test_a_node_boot_up_resets_the_status_and_the_alive_state(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    rx_hb(&l, 0x05u, 0u);
    rx_tpdo1(&l, 0u, 0xFFu, 0u);
    rx_tpdo1(&l, 1u, 0xFFu, MS(5));
    rx_tpdo1(&l, 2u, 0xFFu, MS(10));
    CHECK(oamr_lift_link_alive(&l, MS(10)));
    rx_hb(&l, 0x00u, MS(20)); /* CTL-017 restarted: boot-up message */
    CHECK(!oamr_lift_link_alive(&l, MS(20)));
    CHECK(!l.status_seen && !l.in_sync);
    rx_hb(&l, 0x05u, MS(30));
    CHECK(!oamr_lift_link_alive(&l, MS(30))); /* operational again, but no status in sequence yet */
}

static void test_cmd_result_and_emcy_are_recorded_and_nothing_acts_on_them(void)
{
    bus_t b;
    oamr_lift_link_t l;
    oamr_lift_link_cfg_t c;
    oamr_co_frame_t f;
    unsigned before;

    memset(&b, 0, sizeof(b));
    b.accept = true;
    c = cfg_for(&b);
    CHECK(oamr_lift_link_init(&l, &c, 0u));
    rx_hb(&l, 0x05u, 0u);
    rx_tpdo1(&l, 0u, 12u, 0u); /* cmd_result 12: core heartbeat stale (OD section 6) */
    CHECK(l.status.cmd_result == 12u);
    memset(&f, 0, sizeof(f));
    f.id = 0x090u;
    f.dlc = 8u;
    f.data[0] = 0x30u;
    f.data[1] = 0x81u;
    f.data[2] = 0x10u;
    oamr_lift_link_on_frame(&l, &f, MS(1));
    CHECK(l.emcy_frames == 1u && l.last_emcy_code == 0x8130u);
    f.id = 0x290u;
    oamr_lift_link_on_frame(&l, &f, MS(2));
    CHECK(l.tpdo2_frames == 1u);
    f.id = 0x590u; /* an SDO answer that nobody asked for */
    oamr_lift_link_on_frame(&l, &f, MS(3));
    CHECK(l.unexpected == 1u);
    f.id = 0x190u;
    f.dlc = 7u; /* TPDO1 shorter than 8 bytes */
    oamr_lift_link_on_frame(&l, &f, MS(4));
    CHECK(l.malformed == 1u);
    f.id = 0x710u;
    f.dlc = 2u; /* a heartbeat of two bytes does not refresh the consumer */
    oamr_lift_link_on_frame(&l, &f, MS(5));
    CHECK(l.malformed == 2u);
    before = b.n;
    oamr_lift_link_poll(&l, MS(6));
    CHECK(b.n >= before && only_allowed_frames(&b));
}

int main(void)
{
    RUN(test_frame_layout_is_little_endian_and_six_bytes);
    RUN(test_reason_codes_are_the_i8_table);
    RUN(test_internal_reasons_map_to_the_wire_codes);
    RUN(test_init_refuses_a_bad_configuration);
    RUN(test_permit_frames_every_50_ms_with_counting_sequence_and_boot_id);
    RUN(test_a_late_poll_does_not_make_the_schedule_drift);
    RUN(test_a_refused_frame_is_retried_and_the_sequence_is_not_used_up);
    RUN(test_sequence_wraps_from_65535_to_0);
    RUN(test_a_withdrawal_is_sent_at_once_and_a_grant_waits_for_the_period);
    RUN(test_a_withdrawal_that_the_bus_refuses_is_retried_on_the_next_poll);
    RUN(test_a_refused_withdrawal_is_still_a_deny_when_the_evidence_recovers_before_the_retry);
    RUN(test_a_refused_periodic_grant_cannot_follow_or_replace_a_withdrawal);
    RUN(test_flapping_evidence_while_the_bus_refuses_delivers_one_deny_first);
    RUN(test_a_denial_never_carries_the_reason_zero);
    RUN(test_heartbeat_producer_bootup_then_operational);
    RUN(test_nmt_start_only_for_a_node_that_is_heard_and_not_operational);
    RUN(test_link_alive_needs_heartbeat_operational_and_status_in_sequence);
    RUN(test_heartbeat_timeout_and_status_timeout_are_separate);
    RUN(test_status_counter_gap_rules);
    RUN(test_a_node_boot_up_resets_the_status_and_the_alive_state);
    RUN(test_cmd_result_and_emcy_are_recorded_and_nothing_acts_on_them);
    return TEST_END();
}

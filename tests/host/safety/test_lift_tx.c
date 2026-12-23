/* SPDX-License-Identifier: MIT */
/*
 * The delivery of the permit frames on the lift bus (independent firmware audit, 19 Dec spot-check, finding H3): acceptance by the controller is not transmission.
 * The tests run the real link (firmware/lift_link/src/lift_link.c) on the transmit tracker of firmware/transport (the one of FDCAN1, can_tx_tracker.c) through the
 * mapping of oamr/lift_tx.h, on a model of the 4-element transmit
 * FIFO of FDCAN3 with the registers the tracker reads (TXBRP, TXBTO, TXBCF, TXBCR). The model is strictly in order; it can be blocked (nothing goes out), it can
 * keep the oldest element "on the wire" (a cancel loses the race), and it can flush everything (cancelled without being sent). How the real controller behaves is
 * a first power-up item.
 */
#include "test_harness.h"

#include "oamr/can_tx_tracker.h"
#include "oamr/lift_link.h"
#include "oamr/lift_tx.h"

#include <string.h>

#define MS(x) ((uint64_t)(x) * 1000u)
#define SLOTS 4u
#define NODE 0x10u
#define BASE 0x01u
#define BOOT_ID 0xBEEFu

typedef struct {
    oamr_co_frame_t f;
    bool pending;
    uint32_t order;
} slot_t;

typedef struct {
    slot_t s[SLOTS];
    uint32_t counter;
    uint32_t txbto;
    uint32_t txbcf;
    bool blocked;     /* nothing is transmitted */
    bool lock_oldest; /* the oldest pending element is on the wire: a cancel of it loses */
    oamr_co_frame_t wire[512];
    unsigned nwire;
} fifo_t;

static uint32_t fifo_free(void *ctx)
{
    const fifo_t *f = (const fifo_t *)ctx;
    uint32_t n = 0u;
    unsigned i;

    for (i = 0u; i < SLOTS; ++i) {
        n += f->s[i].pending ? 0u : 1u;
    }
    return n;
}

static bool fifo_add(void *ctx, const void *frame_in, uint32_t *element)
{
    const oamr_co_frame_t *frame = (const oamr_co_frame_t *)frame_in;
    fifo_t *f = (fifo_t *)ctx;
    unsigned i;

    for (i = 0u; i < SLOTS; ++i) {
        if (!f->s[i].pending) {
            f->s[i].f = *frame;
            f->s[i].pending = true;
            f->s[i].order = f->counter++;
            f->txbto &= ~(UINT32_C(1) << i);
            f->txbcf &= ~(UINT32_C(1) << i);
            *element = i;
            return true;
        }
    }
    return false;
}

static uint32_t fifo_pending(void *ctx)
{
    const fifo_t *f = (const fifo_t *)ctx;
    uint32_t m = 0u;
    unsigned i;

    for (i = 0u; i < SLOTS; ++i) {
        m |= f->s[i].pending ? (UINT32_C(1) << i) : 0u;
    }
    return m;
}

static uint32_t fifo_occurred(void *ctx)
{
    return ((const fifo_t *)ctx)->txbto;
}

static uint32_t fifo_cancelled(void *ctx)
{
    return ((const fifo_t *)ctx)->txbcf;
}

static unsigned oldest(const fifo_t *f)
{
    unsigned i;
    unsigned best = SLOTS;

    for (i = 0u; i < SLOTS; ++i) {
        if (f->s[i].pending && (best == SLOTS || f->s[i].order < f->s[best].order)) {
            best = i;
        }
    }
    return best;
}

static void fifo_cancel(void *ctx, uint32_t mask)
{
    fifo_t *f = (fifo_t *)ctx;
    unsigned i;
    const unsigned first = oldest(f);

    for (i = 0u; i < SLOTS; ++i) {
        if ((mask & (UINT32_C(1) << i)) != 0u && f->s[i].pending && !(f->lock_oldest && i == first)) {
            f->s[i].pending = false;
            f->txbcf |= UINT32_C(1) << i;
        }
    }
}

/* n elements go out, oldest first (the order of the FIFO); an element that is cancelled never does. */
static void fifo_transmit(fifo_t *f, unsigned n)
{
    while (n-- > 0u && !f->blocked) {
        const unsigned i = oldest(f);

        if (i == SLOTS) {
            return;
        }
        if (f->nwire < 512u) {
            f->wire[f->nwire++] = f->s[i].f;
        }
        f->s[i].pending = false;
        f->txbto |= UINT32_C(1) << i;
    }
}

static void fifo_flush(fifo_t *f) /* the controller drops everything that is queued (a bus error, a restart) */
{
    unsigned i;

    for (i = 0u; i < SLOTS; ++i) {
        if (f->s[i].pending) {
            f->s[i].pending = false;
            f->txbcf |= UINT32_C(1) << i;
        }
    }
}

static void fifo_vanish(fifo_t *f, unsigned i) /* an element that finishes with neither flag set */
{
    f->s[i].pending = false;
    f->txbto &= ~(UINT32_C(1) << i);
    f->txbcf &= ~(UINT32_C(1) << i);
}

typedef struct {
    fifo_t fifo;
    oamr_can_tx_t tx;
    oamr_lift_link_t l;
    uint64_t now;
} rig_t;

static oamr_can_tx_hw_t hw(void)
{
    oamr_can_tx_hw_t h;

    h.free_level = fifo_free;
    h.add = fifo_add;
    h.pending = fifo_pending;
    h.occurred = fifo_occurred;
    h.cancelled = fifo_cancelled;
    h.cancel = fifo_cancel;
    return h;
}

static void rig_init(rig_t *r, uint32_t reserve)
{
    oamr_lift_link_cfg_t c;
    const oamr_can_tx_hw_t h = hw();

    memset(r, 0, sizeof(*r));
    CHECK(oamr_can_tx_init(&r->tx, &h, &r->fifo, reserve, reserve));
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
    c.send_class = oamr_lift_tx_send_cb;
    c.tx_status = oamr_lift_tx_status_cb;
    c.send_ctx = &r->tx;
    CHECK(oamr_lift_link_init(&r->l, &c, 0u));
}

/* ms passes of 1 ms: the link polls; when transmit is set the controller sends everything that is queued after each poll. */
static void tick(rig_t *r, unsigned ms, bool transmit)
{
    unsigned i;

    for (i = 0u; i < ms; ++i) {
        r->now += MS(1);
        oamr_lift_link_poll(&r->l, r->now);
        if (transmit) {
            fifo_transmit(&r->fifo, SLOTS);
        }
    }
}

/* The nth permit frame (COB-ID 0x410) on the wire from index from on; returns how many there are. */
static unsigned permit_frames_on_wire(const fifo_t *f, unsigned from, bool *permit, uint8_t *reason, uint16_t *seq, unsigned nth)
{
    unsigned i;
    unsigned n = 0u;

    for (i = from; i < f->nwire; ++i) {
        if (f->wire[i].id == 0x410u) {
            if (n == nth) {
                uint16_t boot;

                (void)oamr_lift_permit_decode(f->wire[i].data, f->wire[i].dlc, permit, &boot, seq, reason);
            }
            n++;
        }
    }
    return n;
}

static unsigned grants_on_wire(const fifo_t *f, unsigned from)
{
    unsigned i;
    unsigned n = 0u;

    for (i = from; i < f->nwire; ++i) {
        if (f->wire[i].id == 0x410u && f->wire[i].data[0] == 1u) {
            n++;
        }
    }
    return n;
}

static oamr_co_frame_t other_frame(uint32_t id)
{
    oamr_co_frame_t f;

    memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = 1u;
    return f;
}

/* ---- the mapping on the tracker alone ---- */

static uint64_t clock_us = 1000u;

static bool send(oamr_can_tx_t *t, const oamr_co_frame_t *f, oamr_lift_tx_class_t cls, uint32_t *token)
{
    clock_us += 1000u;
    return oamr_lift_tx_send_cb(t, f, cls, clock_us, token);
}

static oamr_lift_tx_status_t status(oamr_can_tx_t *t, uint32_t token)
{
    clock_us += 1000u;
    return oamr_lift_tx_status_cb(t, token, clock_us);
}

static void test_the_mapping_tells_acceptance_from_transmission(void)
{
    fifo_t f;
    oamr_can_tx_t t;
    const oamr_can_tx_hw_t h = hw();
    const oamr_co_frame_t fr = other_frame(0x410u);
    uint32_t a = 0u;
    uint32_t b = 0u;
    uint32_t c = 0u;

    memset(&f, 0, sizeof(f));
    CHECK(oamr_can_tx_init(&t, &h, &f, 1u, 1u));
    CHECK(send(&t, &fr, OAMR_LIFT_TX_DENY, &a) && a != 0u);
    CHECK(status(&t, a) == OAMR_LIFT_TX_PENDING); /* accepted: not delivered */
    fifo_transmit(&f, 1u);
    CHECK(status(&t, a) == OAMR_LIFT_TX_TRANSMITTED);
    CHECK(status(&t, a) == OAMR_LIFT_TX_TRANSMITTED); /* and it stays known */
    CHECK(send(&t, &fr, OAMR_LIFT_TX_DENY, &b) && b != 0u && b != a);
    fifo_flush(&f);
    CHECK(status(&t, b) == OAMR_LIFT_TX_NOT_SENT); /* cancelled: never went out */
    CHECK(send(&t, &fr, OAMR_LIFT_TX_DENY, &c));
    fifo_vanish(&f, 0u);
    fifo_vanish(&f, 1u);
    CHECK(status(&t, c) == OAMR_LIFT_TX_NOT_SENT); /* neither flag: no claim that it went out */
    CHECK(t.unknown_completions >= 1u);
    CHECK(status(&t, 99999u) != OAMR_LIFT_TX_TRANSMITTED); /* an identity that was never issued is not a delivery */
    CHECK(status(&t, 0u) == OAMR_LIFT_TX_NOT_SENT);
    CHECK(!oamr_lift_tx_send_cb(NULL, &fr, OAMR_LIFT_TX_DENY, clock_us, &a) && a == 0u);
}

static void test_the_last_element_is_for_a_deny(void)
{
    rig_t r;
    const oamr_co_frame_t o = other_frame(0x701u);
    const oamr_co_frame_t d = other_frame(0x410u);
    uint32_t tok = 0u;
    uint32_t deny = 0u;

    rig_init(&r, 1u);
    r.fifo.blocked = true;
    CHECK(send(&r.tx, &o, OAMR_LIFT_TX_OTHER, &tok));
    CHECK(send(&r.tx, &o, OAMR_LIFT_TX_OTHER, &tok));
    CHECK(send(&r.tx, &o, OAMR_LIFT_TX_OTHER, &tok));
    CHECK(!send(&r.tx, &o, OAMR_LIFT_TX_OTHER, &tok)); /* heartbeat and NMT do not take the last element */
    CHECK(!send(&r.tx, &d, OAMR_LIFT_TX_GRANT, &tok)); /* nor does a grant */
    CHECK(r.tx.refused_reserved == 2u);
    CHECK(send(&r.tx, &d, OAMR_LIFT_TX_DENY, &deny));  /* a deny does */
    CHECK(!send(&r.tx, &d, OAMR_LIFT_TX_DENY, &tok));  /* and when nothing at all is free it is refused and counted */
    CHECK(r.tx.refused_full == 1u);
    CHECK(status(&r.tx, deny) == OAMR_LIFT_TX_PENDING);
}

/* ---- the link on the tracker ---- */

/* An accepted grant that is still queued when the decision is withdrawn never goes out: the deny supersedes it. The count of delivered withdrawals starts when the
 * controller says the deny was transmitted, not when it was accepted. */
static void test_an_accepted_but_delayed_grant_is_superseded_by_the_deny(void)
{
    rig_t r;
    bool permit = true;
    uint8_t reason = 0u;
    uint16_t seq = 0u;

    rig_init(&r, 1u);
    r.fifo.blocked = true;
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 60, false); /* a grant at 1 ms and another at 50 ms: both accepted and queued, the bus is stuck */
    CHECK(r.l.permit_frames == 2u);
    CHECK(r.tx.sent[OAMR_CAN_TX_CLASS_TARGET] == 2u && r.tx.targets_cancelled == 0u);
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_BASE_MOVING);
    tick(&r, 1, false);
    CHECK(r.l.permit_withdraw_frames == 1u);      /* accepted ... */
    CHECK(r.l.permit_withdraw_transmitted == 0u); /* ... and not delivered */
    CHECK(r.l.deny_inflight);
    CHECK(r.tx.targets_cancelled == 2u);           /* the grant that was queued ahead of the deny will never go out */
    r.fifo.blocked = false;
    tick(&r, 3, true);
    CHECK(r.l.permit_withdraw_transmitted == 1u && !r.l.deny_inflight && r.l.permit_withdraw_lost == 0u);
    CHECK(grants_on_wire(&r.fifo, 0u) == 0u);     /* no grant ever reached the bus */
    CHECK(permit_frames_on_wire(&r.fifo, 0u, &permit, &reason, &seq, 0u) >= 1u);
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_BASE_MOVING);
}

/* A grant that was already on the wire cannot be recalled: it is on the bus BEFORE the deny (the order of the FIFO) and the lost race is counted. */
static void test_a_grant_on_the_wire_goes_out_before_the_deny_and_the_race_is_counted(void)
{
    rig_t r;
    bool permit = false;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    unsigned mark;

    rig_init(&r, 1u);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 40, true);
    r.fifo.blocked = true;
    r.fifo.lock_oldest = true;
    tick(&r, 20, false); /* the grant of 50 ms is queued and is the oldest element: on the wire */
    mark = r.fifo.nwire;
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_ARM_POSE_UNSAFE);
    tick(&r, 1, false);
    CHECK(r.l.permit_withdraw_frames == 1u && r.l.permit_withdraw_transmitted == 0u);
    r.fifo.blocked = false;
    tick(&r, 3, true);
    CHECK(r.tx.cancel_lost_race == 1u);
    CHECK(r.l.permit_withdraw_transmitted == 1u);
    CHECK(permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 0u) == 2u); /* the grant, then the deny */
    CHECK(permit);                                                                 /* the first one is the grant that could not be recalled */
    (void)permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 1u);
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_ARM_POSE_UNSAFE);
}

/* The deny is accepted but waits for the bus; the evidence recovers meanwhile. No grant is sent before the deny's transmission is known, and the grant that
 * follows is a later frame with a later sequence. */
static void test_a_delayed_deny_holds_back_every_later_grant(void)
{
    rig_t r;
    bool permit = true;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    uint16_t deny_seq;
    unsigned mark;
    uint32_t accepted_grants;

    rig_init(&r, 1u);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 60, true);
    r.fifo.blocked = true;
    mark = r.fifo.nwire;
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_BASE_FAULT);
    tick(&r, 1, false);
    CHECK(r.l.permit_withdraw_frames == 1u && r.l.deny_inflight);
    deny_seq = r.l.seq;
    accepted_grants = r.tx.sent[OAMR_CAN_TX_CLASS_TARGET];
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE); /* the evidence recovers while the deny is still queued */
    tick(&r, 160, false);
    CHECK(r.tx.sent[OAMR_CAN_TX_CLASS_TARGET] == accepted_grants);     /* no grant was accepted: the deny's transmission is not known */
    CHECK(r.l.permit_grants_withheld > 0u);
    CHECK(r.l.seq == deny_seq);
    r.fifo.blocked = false;
    tick(&r, 2, true);
    CHECK(r.l.permit_withdraw_transmitted == 1u && !r.l.deny_inflight);
    tick(&r, 60, true);
    CHECK(permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 0u) >= 2u);
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_BASE_FAULT && seq == deny_seq); /* the first permit frame after the withdrawal is the deny, with its latched reason */
    (void)permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 1u);
    CHECK(permit && reason == 0u && seq != deny_seq);                                    /* and only a later frame grants */
}

/* The deny never goes out (the controller flushed it). It is queued again, with the latched reason and a new sequence, after a short wait; the evidence that
 * recovered meanwhile does not turn it into a grant, and only the frame that is transmitted counts as delivered. */
static void test_a_cancelled_deny_is_sent_again_and_only_the_transmitted_one_counts(void)
{
    rig_t r;
    bool permit = true;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    unsigned mark;
    uint16_t first_deny_seq;

    rig_init(&r, 1u);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 60, true);
    r.fifo.blocked = true;
    mark = r.fifo.nwire;
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_ARM_STATUS_STALE);
    tick(&r, 1, false);
    first_deny_seq = r.l.seq;
    fifo_flush(&r.fifo);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE); /* recovered */
    tick(&r, 1, false);
    CHECK(r.l.permit_withdraw_lost == 1u && r.l.permit_withdraw_transmitted == 0u);
    CHECK(r.l.permit_withdraw_frames == 1u);                      /* not queued again at once */
    tick(&r, 15, false);
    CHECK(r.l.permit_withdraw_frames == 2u && r.l.deny_inflight && r.l.seq != first_deny_seq);
    r.fifo.blocked = false;
    tick(&r, 3, true);
    CHECK(r.l.permit_withdraw_transmitted == 1u && r.l.permit_withdraw_lost == 1u);
    CHECK(permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 0u) >= 1u);
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_ARM_STATUS_STALE); /* the first permit frame on the bus after the withdrawal is the deny, with its latched reason */
}

/* A refused deny (the FIFO is full of other traffic), the evidence recovers, a place falls free: the first permit frame on the bus is the deny. */
static void test_a_refused_deny_then_recovered_evidence_still_sends_the_deny_first(void)
{
    rig_t r;
    const oamr_co_frame_t o = other_frame(0x555u);
    uint32_t e = 0u;
    bool permit = true;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    unsigned mark;
    unsigned i;

    rig_init(&r, 1u);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 60, true);
    r.fifo.blocked = true;
    oamr_can_tx_poll(&r.tx, r.now); /* what went out is settled before another user takes its elements */
    for (i = 0u; i < SLOTS; ++i) {
        CHECK(fifo_add(&r.fifo, &o, &e)); /* the FIFO is full of frames that are not the link's */
    }
    mark = r.fifo.nwire;
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_BASE_MOVING);
    tick(&r, 3, false);
    CHECK(r.l.permit_withdraw_frames == 0u && r.l.permit_tx_failed >= 1u); /* refused, and it is retried */
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);          /* recovered */
    r.fifo.blocked = false;
    fifo_transmit(&r.fifo, 1u);                                            /* one place falls free */
    r.fifo.blocked = true;
    tick(&r, 1, false);
    CHECK(r.l.permit_withdraw_frames == 1u);
    r.fifo.blocked = false;
    tick(&r, 120, true);
    CHECK(r.l.permit_withdraw_transmitted == 1u);
    CHECK(permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 0u) >= 2u);
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_BASE_MOVING); /* the first permit frame after the withdrawal is the deny */
    (void)permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 1u);
    CHECK(permit);                                                      /* the grant follows later */
}

/* Heartbeat and NMT cannot take the element that a deny needs: with the FIFO stuck and filling with heartbeats, the deny of a withdrawal is still accepted. */
static void test_heartbeats_cannot_use_up_the_room_of_a_deny(void)
{
    rig_t r;
    unsigned i;

    rig_init(&r, 1u);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 5, true);
    r.fifo.blocked = true;
    for (i = 0u; i < 4u; ++i) {
        const oamr_co_frame_t o = other_frame(0x701u);

        (void)send(&r.tx, &o, OAMR_LIFT_TX_OTHER, NULL); /* heartbeats are queued: the last element stays free */
    }
    CHECK(fifo_free(&r.fifo) == 1u);
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_BASE_MOVING);
    tick(&r, 1, false);
    CHECK(r.l.permit_withdraw_frames == 1u);
}

/* The latest denial reason is the one that is delivered (flapping keeps the LATEST reason, not the first). */
static void test_a_flapping_decision_delivers_the_latest_denial_reason(void)
{
    rig_t r;
    bool permit = true;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    unsigned mark;

    rig_init(&r, 1u);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 60, true);
    r.fifo.blocked = true;
    mark = r.fifo.nwire;
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_BASE_MOVING);
    tick(&r, 1, false);
    fifo_flush(&r.fifo);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_ARM_MOTION_ACTIVE);
    tick(&r, 20, false);
    r.fifo.blocked = false;
    tick(&r, 3, true);
    CHECK(permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 0u) >= 1u);
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_ARM_MOTION_ACTIVE);
    CHECK(r.l.permit_withdraw_transmitted >= 1u);
}

/* The counterexample of the independent firmware audit, 19 Dec round-4 spot-check (H3 deny accounting): a SECOND withdrawal while the first deny is still in the hardware.
 * grant, deny, the evidence recovers, a deny again before either deny has transmitted. Both denies are accepted; after the drain both are reported transmitted: the ledger is
 * accepted 2 = transmitted 2, lost 0, nothing in flight. (On the first version the token of the first deny was overwritten by the second: transmitted 1.) */
static void test_a_second_withdrawal_before_the_first_deny_transmits_is_booked(void)
{
    rig_t r;
    bool permit = true;
    uint8_t reason = 0u;
    uint16_t seq = 0u;
    unsigned mark;

    rig_init(&r, 1u);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 60, true);
    r.fifo.blocked = true;
    mark = r.fifo.nwire;
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_BASE_MOVING);
    tick(&r, 1, false); /* the first deny: accepted, in the FIFO, the bus is stuck */
    CHECK(r.l.permit_withdraw_frames == 1u && r.l.deny_inflight);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE); /* recovered: no grant may go out */
    tick(&r, 1, false);
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_ARM_POSE_UNSAFE);
    tick(&r, 1, false); /* the second withdrawal, before either deny has transmitted */
    CHECK(r.l.permit_withdraw_frames == 2u);
    r.fifo.blocked = false;
    tick(&r, 6, true);
    CHECK(r.l.permit_withdraw_frames == 2u);
    CHECK(r.l.permit_withdraw_transmitted == 2u); /* accepted 2 = transmitted 2 */
    CHECK(r.l.permit_withdraw_lost == 0u);
    CHECK(!r.l.deny_inflight && !r.l.deny_pending);
    CHECK(permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 0u) >= 2u);
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_BASE_MOVING); /* wire flags 0, 0: the first deny, with its reason ... */
    (void)permit_frames_on_wire(&r.fifo, mark, &permit, &reason, &seq, 1u);
    CHECK(!permit && reason == (uint8_t)OAMR_LIFT_REASON_ARM_POSE_UNSAFE); /* ... then the second, with the latest reason */
}

/* The CLASS of that counterexample: every overlap of withdrawals and retries. A small deterministic generator (a fixed seed) flips the decision, blocks and releases the bus and
 * flushes the FIFO at random moments; after the drain every ACCEPTED deny must be accounted for: accepted = transmitted + lost, nothing in flight or pending, and while any deny was
 * outstanding no grant was accepted. */
static void test_every_accepted_deny_is_booked_in_every_overlap_of_withdrawals_and_retries(void)
{
    uint32_t state = 12345u;
    unsigned trial;

    for (trial = 0u; trial < 300u; ++trial) {
        rig_t r;
        unsigned step;
        bool decision = true;
        uint32_t grants_at_start;
        bool outstanding_at_start;

        rig_init(&r, 1u);
        oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
        tick(&r, 55, true);
        for (step = 0u; step < 40u; ++step) {
            state = state * 1664525u + 1013904223u;
            switch ((state >> 16) % 6u) {
            case 0:
                r.fifo.blocked = !r.fifo.blocked;
                break;
            case 1:
            case 2:
                decision = !decision;
                oamr_lift_link_set_permit(&r.l, decision, decision ? OAMR_LIFT_REASON_NONE : (oamr_lift_reason_t)(2u + ((state >> 8) % 9u)));
                break;
            case 3:
                if ((state >> 24) % 4u == 0u) {
                    fifo_flush(&r.fifo);
                }
                break;
            default:
                break;
            }
            grants_at_start = r.tx.sent[OAMR_CAN_TX_CLASS_TARGET];
            outstanding_at_start = r.l.deny_inflight || r.l.deny_pending;
            tick(&r, 1u + ((state >> 4) % 3u), !r.fifo.blocked);
            CHECK(r.l.permit_withdraw_frames >= r.l.permit_withdraw_transmitted + r.l.permit_withdraw_lost);
            if (outstanding_at_start && (r.l.deny_inflight || r.l.deny_pending)) {
                CHECK(r.tx.sent[OAMR_CAN_TX_CLASS_TARGET] == grants_at_start); /* while a deny is outstanding no grant is accepted */
            }
        }
        r.fifo.blocked = false;
        tick(&r, 120, true);
        CHECK(r.l.permit_withdraw_frames == r.l.permit_withdraw_transmitted + r.l.permit_withdraw_lost);
        CHECK(!r.l.deny_inflight && !r.l.deny_pending);
    }
}

/* The ledger has four places. Four withdrawals pile up in a stuck bus (the FIFO has four elements); the fifth is HELD, not forgotten and not overwriting a place; when the bus
 * moves again all five are accepted, transmitted and booked. */
static void test_a_full_ledger_holds_the_next_withdrawal_and_forgets_none(void)
{
    rig_t r;
    unsigned i;

    rig_init(&r, 1u);
    oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
    tick(&r, 60, true);
    r.fifo.blocked = true;
    for (i = 0u; i < 5u; ++i) {
        oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_BASE_MOVING);
        tick(&r, 1, false);
        oamr_lift_link_set_permit(&r.l, true, OAMR_LIFT_REASON_NONE);
        tick(&r, 1, false);
    }
    CHECK(r.l.permit_withdraw_frames == 4u && r.l.deny_n == 4u);
    oamr_lift_link_set_permit(&r.l, false, OAMR_LIFT_REASON_ARM_MOTION_ACTIVE);
    tick(&r, 3, false);
    CHECK(r.l.deny_pending && r.l.permit_deny_held > 0u); /* the fifth waits for a place */
    r.fifo.blocked = false;
    tick(&r, 40, true);
    CHECK(r.l.permit_withdraw_frames == 5u);
    CHECK(r.l.permit_withdraw_transmitted == 5u && r.l.permit_withdraw_lost == 0u);
    CHECK(!r.l.deny_inflight && !r.l.deny_pending && r.l.deny_n == 0u);
}

int main(void)
{
    RUN(test_the_mapping_tells_acceptance_from_transmission);
    RUN(test_the_last_element_is_for_a_deny);
    RUN(test_an_accepted_but_delayed_grant_is_superseded_by_the_deny);
    RUN(test_a_grant_on_the_wire_goes_out_before_the_deny_and_the_race_is_counted);
    RUN(test_a_delayed_deny_holds_back_every_later_grant);
    RUN(test_a_cancelled_deny_is_sent_again_and_only_the_transmitted_one_counts);
    RUN(test_a_refused_deny_then_recovered_evidence_still_sends_the_deny_first);
    RUN(test_heartbeats_cannot_use_up_the_room_of_a_deny);
    RUN(test_a_flapping_decision_delivers_the_latest_denial_reason);
    RUN(test_a_second_withdrawal_before_the_first_deny_transmits_is_booked);
    RUN(test_every_accepted_deny_is_booked_in_every_overlap_of_withdrawals_and_retries);
    RUN(test_a_full_ledger_holds_the_next_withdrawal_and_forgets_none);
    return TEST_END();
}

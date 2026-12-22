/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/can_tx_tracker.h"

#include <stddef.h>
#include <string.h>

/*
 * The transmit tracker against a model of the controller with a DELAYED bus (independent firmware audit, 18 Dec, finding H2): a 4-element transmit FIFO in strict order,
 * registers TXBRP, TXBTO and TXBCF, a cancel that works on an element that is not yet on the wire and loses to one that is, and a bus that completes only when the test
 * lets it. The wire log is the order in which frames really left.
 */

#define DEPTH 4u
#define NODE 1u

typedef struct {
    uint32_t id;
    uint8_t data[8];
} frame_t;

typedef struct {
    bool used;
    bool pending;
    bool in_flight;
    bool transmitted_flag;
    bool cancelled_flag;
    frame_t f;
} slot_t;

typedef struct {
    slot_t slot[DEPTH];
    uint32_t get;
    uint32_t put;
    frame_t wire[32];
    unsigned n_wire;
    unsigned cancel_ignored_in_flight;
    bool refuse_add;
    bool finish_on_free; /* the bus finishes the oldest frame between the tracker's poll and its add (the controller is faster than the main loop) */
} hw_t;

static hw_t hw;

static bool bus_start(void);
static void bus_finish(void);

static void reclaim(void)
{
    while (hw.slot[hw.get].used && !hw.slot[hw.get].pending) {
        hw.slot[hw.get].used = false;
        hw.get = (hw.get + 1u) % DEPTH;
    }
}

static uint32_t m_free(void *c)
{
    uint32_t n = 0u;
    uint32_t i;

    (void)c;
    if (hw.finish_on_free) {
        hw.finish_on_free = false;
        if (bus_start()) {
            bus_finish();
        }
    }
    reclaim();
    for (i = 0u; i < DEPTH; ++i) {
        n += hw.slot[i].used ? 0u : 1u;
    }
    return n;
}

static bool m_add(void *c, const void *frame, uint32_t *index)
{
    (void)c;
    if (hw.refuse_add || hw.slot[hw.put].used) {
        return false;
    }
    hw.slot[hw.put].used = true;
    hw.slot[hw.put].pending = true;
    hw.slot[hw.put].in_flight = false;
    hw.slot[hw.put].transmitted_flag = false;
    hw.slot[hw.put].cancelled_flag = false;
    hw.slot[hw.put].f = *(const frame_t *)frame;
    *index = hw.put;
    hw.put = (hw.put + 1u) % DEPTH;
    return true;
}

static uint32_t m_pending(void *c)
{
    uint32_t m = 0u;
    uint32_t i;

    (void)c;
    for (i = 0u; i < DEPTH; ++i) {
        m |= hw.slot[i].pending ? (UINT32_C(1) << i) : 0u;
    }
    return m;
}

static uint32_t flag_reads_seen;

static uint32_t m_occurred(void *c)
{
    uint32_t m = 0u;
    uint32_t i;

    (void)c;
    flag_reads_seen++;
    for (i = 0u; i < DEPTH; ++i) {
        m |= hw.slot[i].transmitted_flag ? (UINT32_C(1) << i) : 0u;
    }
    return m;
}

static uint32_t m_cancelled(void *c)
{
    uint32_t m = 0u;
    uint32_t i;

    (void)c;
    for (i = 0u; i < DEPTH; ++i) {
        m |= hw.slot[i].cancelled_flag ? (UINT32_C(1) << i) : 0u;
    }
    return m;
}

static void m_cancel(void *c, uint32_t mask)
{
    uint32_t i;

    (void)c;
    for (i = 0u; i < DEPTH; ++i) {
        if ((mask & (UINT32_C(1) << i)) != 0u && hw.slot[i].used && hw.slot[i].pending) {
            if (hw.slot[i].in_flight) {
                hw.cancel_ignored_in_flight++; /* a frame on the wire cannot be recalled: the transmission completes */
            } else {
                hw.slot[i].pending = false;
                hw.slot[i].cancelled_flag = true;
            }
        }
    }
}

/* The bus takes the oldest pending element (skipping cancelled ones) onto the wire; it completes at bus_finish(). */
static bool bus_start(void)
{
    uint32_t i;

    reclaim();
    for (i = 0u; i < DEPTH; ++i) {
        slot_t *s = &hw.slot[(hw.get + i) % DEPTH];

        if (s->used && s->in_flight) {
            return false; /* one frame at a time */
        }
        if (s->used && s->pending) {
            s->in_flight = true;
            return true;
        }
    }
    return false;
}

static void bus_finish(void)
{
    uint32_t i;

    for (i = 0u; i < DEPTH; ++i) {
        slot_t *s = &hw.slot[i];

        if (s->used && s->in_flight) {
            s->in_flight = false;
            s->pending = false;
            s->transmitted_flag = true;
            if (hw.n_wire < 32u) {
                hw.wire[hw.n_wire++] = s->f;
            }
            reclaim();
            return;
        }
    }
}

static const oamr_can_tx_hw_t ops = {m_free, m_add, m_pending, m_occurred, m_cancelled, m_cancel};

static oamr_can_tx_t tx;

static void setup(uint32_t reserve_target, uint32_t reserve_other)
{
    (void)memset(&hw, 0, sizeof(hw));
    CHECK(oamr_can_tx_init(&tx, &ops, NULL, reserve_target, reserve_other));
}

static frame_t target_frame(uint8_t v)
{
    frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = 0x300u + NODE;
    f.data[0] = v;
    return f;
}

static frame_t zero_frame(void)
{
    return target_frame(0u);
}

static frame_t cw_frame(uint8_t cw)
{
    frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = 0x600u + NODE;
    f.data[0] = 0x2Bu;
    f.data[1] = 0x40u;
    f.data[2] = 0x60u;
    f.data[4] = cw;
    return f;
}

static frame_t sdo_read(uint8_t sub)
{
    frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = 0x600u + NODE;
    f.data[0] = 0x40u;
    f.data[1] = 0x41u;
    f.data[2] = 0x60u;
    f.data[3] = sub;
    return f;
}

static oamr_can_tx_result_t send(frame_t f, uint64_t now)
{
    const oamr_can_tx_class_t cls = oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE);

    return oamr_can_tx_send(&tx, &f, f.id, cls, now);
}

/* The zero velocity frame of a STOP: the caller says so (the classifier cannot tell it from the routine zero of a disabled drive). */
static oamr_can_tx_result_t send_stop_zero(uint64_t now)
{
    frame_t f = zero_frame();

    return oamr_can_tx_send(&tx, &f, f.id, OAMR_CAN_TX_CLASS_STOP_ZERO, now);
}

static void test_the_classes_of_the_drive_frames(void)
{
    frame_t f;

    f = target_frame(5u);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_TARGET);
    f = zero_frame();
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_ZERO);
    f = cw_frame(2u);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_CONTROL);
    f = sdo_read(1u);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_OTHER);
    CHECK(oamr_can_tx_classify_canopen(0x301u, 4u, f.data, NODE) == OAMR_CAN_TX_CLASS_OTHER); /* a velocity id with another length is not a target */
    CHECK(oamr_can_tx_classify_canopen(0x601u, 8u, NULL, NODE) == OAMR_CAN_TX_CLASS_OTHER);
}

static void test_room_is_kept_for_the_stop_traffic(void)
{
    setup(2u, 1u);
    CHECK(send(target_frame(1u), 100u) == OAMR_CAN_TX_SENT);
    CHECK(send(target_frame(2u), 120u) == OAMR_CAN_TX_SENT);
    CHECK(send(target_frame(3u), 140u) == OAMR_CAN_TX_REFUSED_RESERVED); /* two free: the room of the stop */
    CHECK(send(sdo_read(1u), 150u) == OAMR_CAN_TX_SENT);                /* an OTHER frame may use the third element */
    CHECK(send(sdo_read(2u), 160u) == OAMR_CAN_TX_REFUSED_RESERVED);    /* one free: the last element is the stop's */
    CHECK(send(cw_frame(2u), 170u) == OAMR_CAN_TX_SENT);                /* a CONTROL frame takes it (the obsolete targets are asked to cancel first) */
    CHECK(tx.refused_reserved == 2u && tx.refused_full == 0u);
}

static void test_an_old_target_in_the_fifo_does_not_go_out_after_the_stop_decision(void)
{
    setup(2u, 1u);
    CHECK(send(target_frame(1u), 1000u) == OAMR_CAN_TX_SENT);
    CHECK(send(target_frame(2u), 1020u) == OAMR_CAN_TX_SENT);
    CHECK(bus_start()); /* target 1 is on the wire (the bus is slow: a missing acknowledgement, arbitration lost) */
    /* the stop decision: the supervisor sends the quick-stop controlword and the zero targets */
    CHECK(send(cw_frame(2u), 1100u) == OAMR_CAN_TX_SENT);
    CHECK(send_stop_zero(1110u) == OAMR_CAN_TX_SENT);
    CHECK(tx.cancel_requests == 2u);        /* both queued targets were asked to cancel */
    CHECK(hw.cancel_ignored_in_flight == 1u); /* the one on the wire could not be recalled */
    bus_finish();                             /* target 1 completes: it wins the race */
    while (bus_start()) {
        bus_finish();
    }
    oamr_can_tx_poll(&tx, 5000u);
    CHECK(hw.n_wire == 3u);
    CHECK(hw.wire[0].data[0] == 1u && hw.wire[0].id == 0x301u);     /* the frame that was on the wire */
    CHECK(hw.wire[1].id == 0x601u && hw.wire[1].data[4] == 2u);     /* then the quick stop, ahead of the cancelled target 2 */
    CHECK(hw.wire[2].id == 0x301u && hw.wire[2].data[0] == 0u);     /* then the zero target: no non-zero target after the first stop frame */
    CHECK(tx.targets_cancelled == 1u && tx.cancel_lost_race == 1u);
    CHECK(tx.transmitted == 3u);
}

static void test_the_request_and_the_bus_time_are_kept_apart(void)
{
    setup(2u, 1u);
    CHECK(send(cw_frame(2u), 1000u) == OAMR_CAN_TX_SENT); /* the request (the enqueue) at 1000 */
    CHECK(oamr_can_tx_bus_time_of(&tx, 1000u) == 0u);     /* not on the bus yet: no claim */
    oamr_can_tx_poll(&tx, 1500u);
    CHECK(oamr_can_tx_bus_time_of(&tx, 1000u) == 0u);     /* still waiting for the bus */
    CHECK(bus_start());
    bus_finish();
    oamr_can_tx_poll(&tx, 4200u);                         /* the poll that sees it transmitted */
    CHECK(oamr_can_tx_bus_time_of(&tx, 1000u) == 4200u);
    CHECK(oamr_can_tx_bus_time_of(&tx, 999u) == 0u);
    /* The supervisor's first_frame_us is the time of its pass, a little before the clock read inside the send: the first frame at or after it. */
    CHECK(oamr_can_tx_first_bus_time_since(&tx, 990u) == 4200u && oamr_can_tx_first_bus_time_since(&tx, 1000u) == 4200u);
    CHECK(oamr_can_tx_first_bus_time_since(&tx, 1001u) == 0u && oamr_can_tx_first_bus_time_since(&tx, 0u) == 0u);
}

static void test_a_full_queue_of_obsolete_targets_makes_room_for_the_stop(void)
{
    setup(0u, 0u); /* no reserve: the FIFO can fill with targets */
    CHECK(send(target_frame(1u), 100u) == OAMR_CAN_TX_SENT);
    CHECK(send(target_frame(2u), 110u) == OAMR_CAN_TX_SENT);
    CHECK(send(target_frame(3u), 120u) == OAMR_CAN_TX_SENT);
    CHECK(send(target_frame(4u), 130u) == OAMR_CAN_TX_SENT);
    CHECK(m_free(NULL) == 0u);
    CHECK(send(cw_frame(0u), 200u) == OAMR_CAN_TX_SENT); /* the cancel frees the elements (none on the wire), the stop goes in */
    CHECK(tx.cancel_requests == 4u && tx.refused_full == 0u);
    while (bus_start()) {
        bus_finish();
    }
    oamr_can_tx_poll(&tx, 900u);
    CHECK(hw.n_wire == 1u && hw.wire[0].id == 0x601u); /* nothing but the stop left the controller */
    CHECK(tx.targets_cancelled == 4u && tx.cancel_lost_race == 0u);
}

static void test_a_full_queue_that_cannot_be_cancelled_refuses_the_stop_and_the_retry_works(void)
{
    setup(0u, 0u);
    CHECK(send(sdo_read(1u), 100u) == OAMR_CAN_TX_SENT);
    CHECK(send(sdo_read(2u), 110u) == OAMR_CAN_TX_SENT);
    CHECK(send(sdo_read(3u), 120u) == OAMR_CAN_TX_SENT);
    CHECK(send(sdo_read(4u), 130u) == OAMR_CAN_TX_SENT);
    CHECK(send_stop_zero(200u) == OAMR_CAN_TX_REFUSED_FULL); /* nothing to cancel: refused, and counted, never hidden */
    CHECK(send(cw_frame(2u), 210u) == OAMR_CAN_TX_REFUSED_FULL);
    CHECK(tx.refused_full == 2u);
    CHECK(bus_start());
    bus_finish();
    CHECK(send(cw_frame(2u), 300u) == OAMR_CAN_TX_SENT); /* the retry finds the room */
}

static void test_a_cancel_that_wins_and_a_cancel_that_loses_are_both_counted(void)
{
    setup(3u, 1u);
    CHECK(send(target_frame(1u), 100u) == OAMR_CAN_TX_SENT);
    CHECK(bus_start());
    CHECK(oamr_can_tx_cancel_targets(&tx, 110u) == 1u); /* the board does this when the permit is withdrawn */
    CHECK(oamr_can_tx_cancel_targets(&tx, 111u) == 0u); /* not asked twice */
    bus_finish();                                       /* it was already on the wire: TX wins */
    oamr_can_tx_poll(&tx, 200u);
    CHECK(tx.cancel_lost_race == 1u && tx.targets_cancelled == 0u);
    CHECK(send(target_frame(2u), 300u) == OAMR_CAN_TX_SENT);
    CHECK(oamr_can_tx_cancel_targets(&tx, 310u) == 1u); /* this one is still queued: the cancel wins */
    oamr_can_tx_poll(&tx, 320u);
    CHECK(tx.targets_cancelled == 1u && tx.cancel_lost_race == 1u);
    CHECK(!bus_start());
    CHECK(hw.n_wire == 1u);
}

static void test_zero_targets_and_the_controller_refusing_are_handled(void)
{
    setup(2u, 1u);
    /* The STOP frames may use the last element: four stop controlwords fill the FIFO, the fifth is refused as full. (Until 19 Dec every zero frame, the routine cyclic ones included, had this
     * priority and this test filled the four elements with zeros: a stop controlword could find no element.) */
    CHECK(send(cw_frame(2u), 100u) == OAMR_CAN_TX_SENT);
    CHECK(send(cw_frame(0u), 110u) == OAMR_CAN_TX_SENT);
    CHECK(send(cw_frame(0u), 120u) == OAMR_CAN_TX_SENT);
    CHECK(send(cw_frame(0u), 130u) == OAMR_CAN_TX_SENT);
    CHECK(send(cw_frame(0u), 140u) == OAMR_CAN_TX_REFUSED_FULL);
    while (bus_start()) {
        bus_finish();
    }
    hw.refuse_add = true;
    CHECK(send(cw_frame(2u), 200u) == OAMR_CAN_TX_ERROR && tx.errors == 1u);
    CHECK(oamr_can_tx_send(&tx, NULL, 1u, OAMR_CAN_TX_CLASS_OTHER, 1u) == OAMR_CAN_TX_ERROR);
    CHECK(!oamr_can_tx_init(&tx, &ops, NULL, 0u, 1u)); /* the reserve for targets is at least the reserve for the others */
}

static oamr_can_tx_result_t send_ex(frame_t f, uint64_t now, uint32_t *seq)
{
    const oamr_can_tx_class_t cls = oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE);

    return oamr_can_tx_send_ex(&tx, &f, f.id, cls, now, seq);
}

static void test_a_request_has_an_identity_and_a_later_frame_is_never_credited_to_it(void)
{
    uint32_t a = 0u;
    uint32_t b = 0u;
    uint64_t t = 99u;

    setup(2u, 1u);
    {
        frame_t z = zero_frame();

        CHECK(oamr_can_tx_send_ex(&tx, &z, z.id, OAMR_CAN_TX_CLASS_STOP_ZERO, 100u, &a) == OAMR_CAN_TX_SENT && a != 0u);
    }
    CHECK(send_ex(cw_frame(2u), 100u, &b) == OAMR_CAN_TX_SENT && b != 0u && b != a); /* the same time: the time is no identity */
    CHECK(oamr_can_tx_outcome(&tx, a, &t) == OAMR_CAN_TX_OUTCOME_PENDING && t == 0u);
    CHECK(oamr_can_tx_outcome(&tx, b, &t) == OAMR_CAN_TX_OUTCOME_PENDING);
    CHECK(bus_start());
    bus_finish(); /* the first frame of the FIFO leaves, the second does not */
    oamr_can_tx_poll(&tx, 200u);
    CHECK(oamr_can_tx_outcome(&tx, a, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED && t == 200u);
    CHECK(oamr_can_tx_outcome(&tx, b, &t) == OAMR_CAN_TX_OUTCOME_PENDING && t == 0u); /* the later controlword is not credited with the transmission of the zero frame */
    CHECK(bus_start());
    bus_finish();
    oamr_can_tx_poll(&tx, 300u);
    CHECK(oamr_can_tx_outcome(&tx, b, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED && t == 300u);
    CHECK(oamr_can_tx_outcome(&tx, 0u, &t) == OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED);
    CHECK(oamr_can_tx_outcome(&tx, b + 100u, &t) == OAMR_CAN_TX_OUTCOME_PENDING); /* an identity that was never issued */
    CHECK(oamr_can_tx_outcome(NULL, a, &t) == OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED);
}

static void test_a_refused_frame_has_no_identity_and_old_evidence_is_gone_not_invented(void)
{
    uint32_t first = 0u;
    uint32_t s = 0u;
    uint64_t t = 0u;
    unsigned i;

    setup(2u, 1u);
    hw.refuse_add = true;
    s = 77u;
    CHECK(send_ex(cw_frame(2u), 100u, &s) == OAMR_CAN_TX_ERROR && s == 0u);
    hw.refuse_add = false;
    CHECK(send_ex(cw_frame(2u), 110u, &first) == OAMR_CAN_TX_SENT && first != 0u);
    CHECK(bus_start());
    bus_finish();
    oamr_can_tx_poll(&tx, 120u);
    CHECK(oamr_can_tx_outcome(&tx, first, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED);
    for (i = 0u; i < OAMR_CAN_TX_DONE_RING + 2u; ++i) { /* more stop frames than the ring keeps */
        CHECK(send_ex(cw_frame(0u), 200u + i, &s) == OAMR_CAN_TX_SENT);
        CHECK(bus_start());
        bus_finish();
        oamr_can_tx_poll(&tx, 300u + i);
    }
    CHECK(oamr_can_tx_outcome(&tx, first, &t) == OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED && t == 0u); /* no claim from evidence that is no longer kept */
    CHECK(oamr_can_tx_outcome(&tx, s, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED);
}

static void test_routine_zeros_are_coalesced_and_never_take_the_last_element(void)
{
    uint32_t first = 0u;
    uint32_t again = 0u;
    unsigned i;

    setup(2u, 1u);
    CHECK(send_ex(zero_frame(), 100u, &first) == OAMR_CAN_TX_SENT && first != 0u);
    for (i = 0u; i < 20u; ++i) { /* 20 cyclic zeros while the bus is slow */
        CHECK(send_ex(zero_frame(), 110u + i, &again) == OAMR_CAN_TX_COALESCED && again == first);
    }
    CHECK(tx.coalesced == 20u && tx.sent[OAMR_CAN_TX_CLASS_ZERO] == 1u && m_free(NULL) == 3u); /* one element, however many zeros */
    CHECK(send(sdo_read(1u), 200u) == OAMR_CAN_TX_SENT);
    CHECK(send(sdo_read(2u), 205u) == OAMR_CAN_TX_SENT);
    CHECK(send(sdo_read(3u), 210u) == OAMR_CAN_TX_REFUSED_RESERVED); /* one element is left and it is the stop's */
    CHECK(send(target_frame(1u), 220u) == OAMR_CAN_TX_REFUSED_RESERVED);
    CHECK(send(cw_frame(2u), 230u) == OAMR_CAN_TX_SENT); /* the stop controlword has its element */
    CHECK(m_free(NULL) == 0u && tx.refused_full == 0u);
    while (bus_start()) {
        bus_finish();
    }
    oamr_can_tx_poll(&tx, 900u);
    CHECK(send(zero_frame(), 1000u) == OAMR_CAN_TX_SENT); /* the zero that was waiting is gone: the next one is queued again */
}

static void test_a_stop_controlword_has_an_element_whatever_the_routine_traffic_is(void)
{
    unsigned seed = 12345u;
    unsigned step;

    setup(2u, 1u);
    for (step = 0u; step < 2000u; ++step) {
        uint32_t i;
        bool stop_waiting = false;
        const uint64_t now = 1000u + step;

        seed = seed * 1103515245u + 12345u;
        switch ((seed >> 16) % 7u) {
        case 0:
            (void)send(zero_frame(), now);
            break;
        case 1:
            (void)send(target_frame((uint8_t)(1u + (seed >> 24) % 200u)), now);
            break;
        case 2:
            (void)send(sdo_read((uint8_t)(seed >> 24)), now);
            break;
        case 3:
            (void)send(cw_frame(0x0Fu), now); /* an enable controlword is not a stop */
            break;
        case 4:
            (void)send(cw_frame(0x80u), now); /* nor is the fault reset */
            break;
        default:
            if (bus_start()) {
                bus_finish();
            }
            oamr_can_tx_poll(&tx, now);
            break;
        }
        for (i = 0u; i < OAMR_CAN_TX_MAX_ELEMENTS; ++i) {
            if ((tx.tracked & (UINT32_C(1) << i)) != 0u && (tx.element[i].cls == OAMR_CAN_TX_CLASS_CONTROL || tx.element[i].cls == OAMR_CAN_TX_CLASS_STOP_ZERO)) {
                stop_waiting = true;
            }
        }
        if (!stop_waiting) {
            CHECK(m_free(NULL) >= 1u); /* with nothing but routine traffic in the FIFO, an element is always left for the stop */
        }
    }
    CHECK(send(cw_frame(2u), 9000u) == OAMR_CAN_TX_SENT);
}

static void test_only_stop_commands_get_stop_priority(void)
{
    frame_t f;

    f = cw_frame(0x00u);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_CONTROL); /* disable voltage */
    f = cw_frame(0x02u);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_CONTROL); /* quick stop */
    f = cw_frame(0x06u);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_COMMAND); /* shutdown */
    f = cw_frame(0x07u);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_COMMAND); /* switch on */
    f = cw_frame(0x0Fu);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_COMMAND); /* enable operation */
    f = cw_frame(0x80u);
    CHECK(oamr_can_tx_classify_canopen(f.id, 8u, f.data, NODE) == OAMR_CAN_TX_CLASS_COMMAND); /* fault reset */
    setup(2u, 1u);
    CHECK(send(sdo_read(1u), 100u) == OAMR_CAN_TX_SENT);
    CHECK(send(sdo_read(2u), 105u) == OAMR_CAN_TX_SENT);
    CHECK(send(sdo_read(3u), 110u) == OAMR_CAN_TX_SENT);
    CHECK(send(cw_frame(0x0Fu), 120u) == OAMR_CAN_TX_REFUSED_RESERVED); /* the enable sequence waits for room like any other frame */
    CHECK(send(cw_frame(0x80u), 130u) == OAMR_CAN_TX_REFUSED_RESERVED);
    CHECK(send(cw_frame(0x00u), 140u) == OAMR_CAN_TX_SENT);             /* a stop does not */
}

/* 22 Dec follow-up check, F2: a command queued before a stop controlword is cancelled; it never drains after the stop. Routine frames are left alone. */
static void test_a_stop_controlword_cancels_the_commands_queued_before_it(void)
{
    setup(1u, 1u);
    CHECK(send(cw_frame(0x00u), 100u) == OAMR_CAN_TX_SENT); /* the stop of the last episode, still queued */
    CHECK(send(cw_frame(0x06u), 110u) == OAMR_CAN_TX_SENT); /* a shutdown behind it */
    CHECK(send(sdo_read(1u), 115u) == OAMR_CAN_TX_SENT);
    CHECK(tx.cancel_requests == 0u);
    CHECK(send(cw_frame(0x00u), 130u) == OAMR_CAN_TX_SENT); /* the stop of the new episode */
    CHECK(tx.cancel_requests == 1u && tx.commands_cancelled == 1u);
    while (bus_start()) {
        bus_finish();
    }
    oamr_can_tx_poll(&tx, 5000u);
    CHECK(hw.n_wire == 3u);
    CHECK(hw.wire[0].id == 0x601u && hw.wire[0].data[0] == 0x2Bu && hw.wire[0].data[4] == 0x00u);
    CHECK(hw.wire[1].id == 0x601u && hw.wire[1].data[0] == 0x40u); /* the SDO read */
    CHECK(hw.wire[2].id == 0x601u && hw.wire[2].data[0] == 0x2Bu && hw.wire[2].data[4] == 0x00u);
    CHECK(tx.sent[OAMR_CAN_TX_CLASS_COMMAND] == 1u && tx.cancel_lost_race == 0u);
}

static void test_a_stop_zero_is_served_only_by_a_waiting_stop_zero(void)
{
    uint32_t a = 0u;
    uint32_t b = 0u;
    uint32_t c = 0u;
    frame_t z = zero_frame();

    setup(2u, 1u);
    CHECK(send_ex(zero_frame(), 100u, &a) == OAMR_CAN_TX_SENT);                    /* a routine zero is waiting */
    CHECK(oamr_can_tx_send_ex(&tx, &z, z.id, OAMR_CAN_TX_CLASS_STOP_ZERO, 110u, &b) == OAMR_CAN_TX_SENT && b != a); /* the zero of a stop is its own element */
    CHECK(oamr_can_tx_send_ex(&tx, &z, z.id, OAMR_CAN_TX_CLASS_STOP_ZERO, 120u, &c) == OAMR_CAN_TX_COALESCED && c == b);
    CHECK(send_ex(zero_frame(), 130u, &c) == OAMR_CAN_TX_COALESCED); /* a routine zero is served by either */
    CHECK(tx.sent[OAMR_CAN_TX_CLASS_STOP_ZERO] == 1u && tx.sent[OAMR_CAN_TX_CLASS_ZERO] == 1u && tx.coalesced == 2u);
}

static void test_the_completion_of_a_frame_is_accounted_when_the_controller_reuses_its_buffer(void)
{
    uint32_t old_seq = 0u;
    uint32_t new_seq = 0u;
    uint32_t s = 0u;
    uint64_t t = 0u;
    unsigned i;

    setup(0u, 0u);
    CHECK(send_ex(cw_frame(0u), 100u, &old_seq) == OAMR_CAN_TX_SENT);
    for (i = 0u; i < 3u; ++i) {
        CHECK(send_ex(cw_frame(0u), 110u + i, &s) == OAMR_CAN_TX_SENT);
    }
    CHECK(m_free(NULL) == 0u);
    /* The oldest frame goes out after the poll of the tracker and before its request for a new element: the controller reuses that buffer at once. */
    hw.finish_on_free = true;
    CHECK(send_ex(cw_frame(2u), 500u, &new_seq) == OAMR_CAN_TX_SENT);
    CHECK(tx.retired_before_reuse == 1u && tx.transmitted == 1u);
    CHECK(oamr_can_tx_outcome(&tx, old_seq, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED && t == 500u); /* the old request kept its outcome ... */
    CHECK(oamr_can_tx_outcome(&tx, new_seq, &t) == OAMR_CAN_TX_OUTCOME_PENDING && t == 0u);        /* ... and the new one is not credited with it */
    while (bus_start()) {
        bus_finish();
    }
    oamr_can_tx_poll(&tx, 900u);
    CHECK(oamr_can_tx_outcome(&tx, new_seq, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED && t == 900u && tx.unknown_completions == 0u);
}

static uint64_t fence_value;
static unsigned fence_calls;
static unsigned fence_saw_flags_read_first;
static uint32_t fence_baseline;

static uint64_t t_fence(void *c)
{
    (void)c;
    fence_calls++;
    if (flag_reads_seen > fence_baseline) {
        fence_saw_flags_read_first++; /* TXBTO was read since the poll began */
    }
    return fence_value;
}

static uint64_t t_clock(void *c)
{
    (void)c;
    return 7777u;
}

/* Round 5, finding H2: the time of a transmission is read AFTER the completion flags, with the receive path taken up to date at the same moment (the fence); a transmission dated without it is
 * reported by the controller but its order against the receive stamps is not known. */
static void test_a_transmission_dated_without_a_fence_is_known_but_not_ordered(void)
{
    uint32_t seq = 0u;
    uint64_t t = 0u;
    frame_t f = cw_frame(2u);

    setup(2u, 1u);
    CHECK(oamr_can_tx_send_ex(&tx, &f, f.id, OAMR_CAN_TX_CLASS_CONTROL, 1000u, &seq) == OAMR_CAN_TX_SENT);
    CHECK(bus_start());
    bus_finish();
    oamr_can_tx_poll(&tx, 4200u);
    CHECK(oamr_can_tx_outcome(&tx, seq, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED && t == 4200u); /* what the CAN3 lift link uses: unchanged */
    t = 0u;
    CHECK(oamr_can_tx_ordered_outcome(&tx, seq, &t) == OAMR_CAN_TX_OUTCOME_NOT_TRANSMITTED); /* no claim of order ... */
    CHECK(t == 4200u);                                                                       /* ... but the time that is known is still given */
}

static void test_the_fence_dates_the_transmission_after_the_flags_and_the_acceptance_after_the_add(void)
{
    uint32_t seq = 0u;
    uint64_t t = 0u;
    frame_t f = cw_frame(2u);

    setup(2u, 1u);
    oamr_can_tx_set_time_source(&tx, t_clock, t_fence);
    fence_value = 9000u;
    fence_calls = 0u;
    fence_saw_flags_read_first = 0u;
    CHECK(oamr_can_tx_send_ex(&tx, &f, f.id, OAMR_CAN_TX_CLASS_CONTROL, 1000u, &seq) == OAMR_CAN_TX_SENT);
    CHECK(oamr_can_tx_accept_time(&tx, seq) == 7777u); /* the clock read right after the controller took the frame, not the time that the caller passed */
    oamr_can_tx_poll(&tx, 1500u);
    CHECK(fence_calls == 0u); /* nothing finished: no fence, no drain of the receive path */
    CHECK(bus_start());
    bus_finish();
    fence_baseline = flag_reads_seen; /* the flags of the poll below must be read before the fence is called */
    oamr_can_tx_poll(&tx, 4200u);
    CHECK(fence_calls == 1u && fence_saw_flags_read_first == 1u);
    CHECK(oamr_can_tx_ordered_outcome(&tx, seq, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED && t == 9000u); /* the fence's time, not the time that the caller passed */
    CHECK(oamr_can_tx_accept_time(&tx, seq) == 7777u);                                                /* kept with the completion */
}

static void test_a_completion_found_when_the_controller_reuses_the_buffer_is_dated_by_the_fence(void)
{
    uint32_t old_seq = 0u;
    uint32_t new_seq = 0u;
    uint64_t t = 0u;
    frame_t f = cw_frame(2u);

    setup(2u, 1u);
    oamr_can_tx_set_time_source(&tx, t_clock, t_fence);
    fence_value = 6000u;
    CHECK(oamr_can_tx_send_ex(&tx, &f, f.id, OAMR_CAN_TX_CLASS_CONTROL, 100u, &old_seq) == OAMR_CAN_TX_SENT);
    CHECK(bus_start());
    bus_finish();
    hw.finish_on_free = false;
    f = cw_frame(0u);
    CHECK(oamr_can_tx_send_ex(&tx, &f, f.id, OAMR_CAN_TX_CLASS_CONTROL, 200u, &new_seq) == OAMR_CAN_TX_SENT);
    CHECK(oamr_can_tx_ordered_outcome(&tx, old_seq, &t) == OAMR_CAN_TX_OUTCOME_TRANSMITTED && t == 6000u);
}

int main(void)
{
    RUN(test_routine_zeros_are_coalesced_and_never_take_the_last_element);
    RUN(test_a_stop_controlword_has_an_element_whatever_the_routine_traffic_is);
    RUN(test_only_stop_commands_get_stop_priority);
    RUN(test_a_stop_controlword_cancels_the_commands_queued_before_it);
    RUN(test_a_stop_zero_is_served_only_by_a_waiting_stop_zero);
    RUN(test_the_completion_of_a_frame_is_accounted_when_the_controller_reuses_its_buffer);
    RUN(test_a_request_has_an_identity_and_a_later_frame_is_never_credited_to_it);
    RUN(test_a_refused_frame_has_no_identity_and_old_evidence_is_gone_not_invented);
    RUN(test_the_classes_of_the_drive_frames);
    RUN(test_room_is_kept_for_the_stop_traffic);
    RUN(test_an_old_target_in_the_fifo_does_not_go_out_after_the_stop_decision);
    RUN(test_the_request_and_the_bus_time_are_kept_apart);
    RUN(test_a_full_queue_of_obsolete_targets_makes_room_for_the_stop);
    RUN(test_a_full_queue_that_cannot_be_cancelled_refuses_the_stop_and_the_retry_works);
    RUN(test_a_cancel_that_wins_and_a_cancel_that_loses_are_both_counted);
    RUN(test_zero_targets_and_the_controller_refusing_are_handled);
    RUN(test_a_transmission_dated_without_a_fence_is_known_but_not_ordered);
    RUN(test_the_fence_dates_the_transmission_after_the_flags_and_the_acceptance_after_the_add);
    RUN(test_a_completion_found_when_the_controller_reuses_the_buffer_is_dated_by_the_fence);
    return TEST_END();
}

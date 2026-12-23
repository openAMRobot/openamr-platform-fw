/* SPDX-License-Identifier: MIT */
/*
 * The capacity of the transmit FIFO of FDCAN1 for the STOP traffic, with the PRODUCTION numbers (oamr_drive_config.h: the depth and the two reserves), against a model of the controller with a
 * delayed bus (independent firmware audit, 19 Dec round-4 spot-check, finding "TX capacity"). The class: every stop command of an escalation and its retries - the quick-stop controlword,
 * the zero targets of the stop, the disable-voltage controlword - gets an element, whatever routine traffic is in the FIFO and however long the bus is stuck. Admission is not latency: a stuck bus
 * delays a frame whatever the capacity is.
 */
#include "test_harness.h"

#include "oamr/can_tx_tracker.h"
#include "oamr_drive_config.h"

#include <stddef.h>
#include <string.h>

#define MAXD 32u
#define NODE OAMR_ZLAC_NODE_ID

/* The distinct stop frames that can be outstanding at once: the quick-stop controlword, the stop-zero (a retry of it is coalesced), the disable-voltage controlword (the supervisor does not
 * queue a retry of a controlword whose previous request is still queued: test_motion_supervisor.c). */
#define STOP_FRAMES 3u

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

static struct {
    uint32_t depth;
    slot_t slot[MAXD];
    uint32_t get;
    uint32_t put;
} hw;

static oamr_can_tx_t tx;

static void reclaim(void)
{
    while (hw.slot[hw.get].used && !hw.slot[hw.get].pending) {
        hw.slot[hw.get].used = false;
        hw.get = (hw.get + 1u) % hw.depth;
    }
}

static uint32_t m_free(void *c)
{
    uint32_t i;
    uint32_t n = 0u;

    (void)c;
    reclaim();
    for (i = 0u; i < hw.depth; ++i) {
        n += hw.slot[i].used ? 0u : 1u;
    }
    return n;
}

static bool m_add(void *c, const void *frame, uint32_t *index)
{
    (void)c;
    if (hw.slot[hw.put].used) {
        return false;
    }
    hw.slot[hw.put].used = true;
    hw.slot[hw.put].pending = true;
    hw.slot[hw.put].in_flight = false;
    hw.slot[hw.put].transmitted_flag = false;
    hw.slot[hw.put].cancelled_flag = false;
    hw.slot[hw.put].f = *(const frame_t *)frame;
    *index = hw.put;
    hw.put = (hw.put + 1u) % hw.depth;
    return true;
}

static uint32_t mask_of(int which)
{
    uint32_t m = 0u;
    uint32_t i;

    for (i = 0u; i < hw.depth; ++i) {
        const bool bit = (which == 0) ? hw.slot[i].pending : (which == 1) ? hw.slot[i].transmitted_flag : hw.slot[i].cancelled_flag;

        m |= bit ? (UINT32_C(1) << i) : 0u;
    }
    return m;
}

static uint32_t m_pending(void *c)
{
    (void)c;
    return mask_of(0);
}

static uint32_t m_occurred(void *c)
{
    (void)c;
    return mask_of(1);
}

static uint32_t m_cancelled(void *c)
{
    (void)c;
    return mask_of(2);
}

static void m_cancel(void *c, uint32_t mask)
{
    uint32_t i;

    (void)c;
    for (i = 0u; i < hw.depth; ++i) {
        if ((mask & (UINT32_C(1) << i)) != 0u && hw.slot[i].used && hw.slot[i].pending && !hw.slot[i].in_flight) {
            hw.slot[i].pending = false;
            hw.slot[i].cancelled_flag = true;
        }
    }
}

static bool bus_start(void)
{
    uint32_t i;

    reclaim();
    for (i = 0u; i < hw.depth; ++i) {
        slot_t *s = &hw.slot[(hw.get + i) % hw.depth];

        if (s->used && s->in_flight) {
            return false;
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

    for (i = 0u; i < hw.depth; ++i) {
        slot_t *s = &hw.slot[i];

        if (s->used && s->in_flight) {
            s->in_flight = false;
            s->pending = false;
            s->transmitted_flag = true;
            reclaim();
            return;
        }
    }
}

static const oamr_can_tx_hw_t ops = {m_free, m_add, m_pending, m_occurred, m_cancelled, m_cancel};

/* The production configuration: the depth of the FIFO and the two reserves that board_can1_start() hands to the tracker. */
static void setup_production(void)
{
    (void)memset(&hw, 0, sizeof(hw));
    hw.depth = OAMR_CAN1_TX_FIFO_ELEMENTS;
    CHECK(oamr_can_tx_init(&tx, &ops, NULL, OAMR_CAN1_TX_RESERVE_TARGET, OAMR_CAN1_TX_RESERVE_OTHER));
}

static frame_t target_frame(uint8_t v)
{
    frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = 0x300u + NODE;
    f.data[0] = v;
    return f;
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

static oamr_can_tx_result_t send_stop_zero(uint64_t now)
{
    frame_t f = target_frame(0u);

    return oamr_can_tx_send(&tx, &f, f.id, OAMR_CAN_TX_CLASS_STOP_ZERO, now);
}

static bool accepted(oamr_can_tx_result_t r)
{
    return r == OAMR_CAN_TX_SENT || r == OAMR_CAN_TX_COALESCED;
}

static void test_the_elements_kept_free_cover_every_stop_frame_that_can_be_outstanding(void)
{
    CHECK(OAMR_CAN1_TX_RESERVE_OTHER >= STOP_FRAMES);   /* a routine frame never takes an element that a stop frame needs */
    CHECK(OAMR_CAN1_TX_RESERVE_TARGET >= OAMR_CAN1_TX_RESERVE_OTHER);
    CHECK(OAMR_CAN1_TX_FIFO_ELEMENTS > OAMR_CAN1_TX_RESERVE_TARGET);
}

/* The audit's sequence, with the production reserves and no completion: a routine zero and one SDO read, then the escalation. */
static void test_a_quick_stop_then_its_zero_then_the_disable_voltage_is_accepted_behind_routine_traffic(void)
{
    frame_t zero = target_frame(0u);

    setup_production();
    CHECK(oamr_can_tx_send(&tx, &zero, zero.id, OAMR_CAN_TX_CLASS_ZERO, 100u) == OAMR_CAN_TX_SENT);
    CHECK(send(sdo_read(1u), 110u) == OAMR_CAN_TX_SENT);
    CHECK(accepted(send(cw_frame(2u), 200u)));  /* the quick stop */
    CHECK(accepted(send_stop_zero(210u)));      /* its zero targets */
    CHECK(accepted(send(cw_frame(0u), 220u)));  /* the Y32 opens during the stop: the disable voltage */
    CHECK(tx.refused_full == 0u && tx.refused_reserved == 0u);
}

/* The most that routine traffic can put in: it is refused at some point, and then the whole escalation still goes in. */
static void test_the_fullest_routine_traffic_leaves_room_for_the_whole_escalation(void)
{
    unsigned i;

    setup_production();
    for (i = 0u; i < 64u; ++i) {
        (void)send(sdo_read((uint8_t)i), 100u + i);
        (void)send(target_frame((uint8_t)(i + 1u)), 100u + i);
    }
    CHECK(tx.refused_reserved > 0u); /* routine traffic did reach its limit */
    CHECK(accepted(send(cw_frame(2u), 1000u)));
    CHECK(accepted(send_stop_zero(1010u)));
    CHECK(accepted(send(cw_frame(0u), 1020u)));
    CHECK(tx.refused_full == 0u);
}

/* Retries of the stop, the way the supervisor makes them: a controlword is not queued again while its previous request is queued; the stop-zero is coalesced. Any number of rounds. */
static void test_the_retries_of_a_stop_on_a_stuck_bus_always_find_room(void)
{
    uint32_t qs = 0u;
    uint32_t dis = 0u;
    unsigned i;
    frame_t f;

    setup_production();
    for (i = 0u; i < 8u; ++i) {
        (void)send(sdo_read((uint8_t)i), 50u + i);
    }
    for (i = 0u; i < 200u; ++i) {
        uint32_t seq = 0u;
        const uint64_t now = 1000u + 10u * i;

        if (qs == 0u || oamr_can_tx_outcome(&tx, qs, NULL) != OAMR_CAN_TX_OUTCOME_PENDING) {
            f = cw_frame(2u);
            CHECK(accepted(oamr_can_tx_send_ex(&tx, &f, f.id, OAMR_CAN_TX_CLASS_CONTROL, now, &seq)));
            qs = seq;
        }
        CHECK(accepted(send_stop_zero(now)));
        if (i >= 20u && (dis == 0u || oamr_can_tx_outcome(&tx, dis, NULL) != OAMR_CAN_TX_OUTCOME_PENDING)) {
            f = cw_frame(0u);
            CHECK(accepted(oamr_can_tx_send_ex(&tx, &f, f.id, OAMR_CAN_TX_CLASS_CONTROL, now, &seq)));
            dis = seq;
        }
        (void)send(sdo_read((uint8_t)i), now); /* routine traffic goes on and is refused or accepted, never at the stop's cost */
    }
    CHECK(tx.refused_full == 0u);
}

/* A random mix of routine traffic, bus progress and stop episodes (escalations and retries included, not only one stop at the end): no stop frame is ever refused. */
static uint32_t rng_state = 12345u;

static uint32_t rnd(uint32_t n)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return (rng_state >> 8) % n;
}

static void test_random_traffic_with_stop_escalations_and_retries_never_refuses_a_stop_frame(void)
{
    uint32_t qs = 0u;
    uint32_t dis = 0u;
    unsigned step;
    unsigned stop_attempts = 0u;
    frame_t f;
    uint64_t now = 1000u;

    setup_production();
    for (step = 0u; step < 40000u; ++step) {
        uint32_t seq = 0u;

        now += 7u;
        switch (rnd(12u)) {
        case 0:
        case 1:
            (void)send(target_frame((uint8_t)(1u + rnd(200u))), now);
            break;
        case 2: {
            frame_t z = target_frame(0u);

            (void)oamr_can_tx_send(&tx, &z, z.id, OAMR_CAN_TX_CLASS_ZERO, now);
            break;
        }
        case 3:
        case 4:
            (void)send(sdo_read((uint8_t)rnd(250u)), now);
            break;
        case 5:
        case 6:
            (void)bus_start();
            break;
        case 7:
        case 8:
            bus_finish();
            break;
        case 9:
            oamr_can_tx_poll(&tx, now);
            break;
        case 10: /* the quick stop, or its retry when its previous request is no longer queued */
            if (qs == 0u || oamr_can_tx_outcome(&tx, qs, NULL) != OAMR_CAN_TX_OUTCOME_PENDING) {
                f = cw_frame(2u);
                stop_attempts++;
                CHECK(accepted(oamr_can_tx_send_ex(&tx, &f, f.id, OAMR_CAN_TX_CLASS_CONTROL, now, &seq)));
                qs = seq;
            }
            stop_attempts++;
            CHECK(accepted(send_stop_zero(now)));
            break;
        default: /* the escalation: the disable voltage, or its retry when its previous request is no longer queued */
            if (dis == 0u || oamr_can_tx_outcome(&tx, dis, NULL) != OAMR_CAN_TX_OUTCOME_PENDING) {
                f = cw_frame(0u);
                stop_attempts++;
                CHECK(accepted(oamr_can_tx_send_ex(&tx, &f, f.id, OAMR_CAN_TX_CLASS_CONTROL, now, &seq)));
                dis = seq;
            }
            stop_attempts++;
            CHECK(accepted(send_stop_zero(now)));
            break;
        }
    }
    CHECK(stop_attempts > 3000u);
    CHECK(tx.refused_full == 0u);
}

int main(void)
{
    RUN(test_the_elements_kept_free_cover_every_stop_frame_that_can_be_outstanding);
    RUN(test_a_quick_stop_then_its_zero_then_the_disable_voltage_is_accepted_behind_routine_traffic);
    RUN(test_the_fullest_routine_traffic_leaves_room_for_the_whole_escalation);
    RUN(test_the_retries_of_a_stop_on_a_stuck_bus_always_find_room);
    RUN(test_random_traffic_with_stop_escalations_and_retries_never_refuses_a_stop_frame);
    return TEST_END();
}

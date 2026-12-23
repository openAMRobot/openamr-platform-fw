/* SPDX-License-Identifier: MIT */
/*
 * The motion supervisor: the enable sequence, the refusal of an enable request that finds a condition missing, every stop cause with its response,
 * and that nothing re-enables by itself. The drive is a small model here: it follows the controlwords the supervisor sends and answers with a
 * statusword; faults and a silent drive are injected.
 */
#include "test_harness.h"

#include "oamr/motion_supervisor.h"

#include <stddef.h>
#include <string.h>

#define MS 1000u

typedef struct {
    uint16_t cw[64];
    uint64_t cw_us[64];
    unsigned n_cw;
    unsigned zero_targets;
    bool accept_cw;      /* the controller takes the frame */
    bool drive_follows;  /* the drive reacts to the controlwords */
    uint16_t statusword; /* what the drive shows now */
    bool quick_stop_ends_disabled; /* the drive leaves quick stop by itself */
    bool fault_reset_works;
    uint64_t now;
    /* The transmit side of the controller and the receive path (finding H2): every accepted controlword is a request with an identity. */
    uint32_t next_req;
    uint32_t last_req;
    uint64_t req_enq[128];
    uint64_t req_tx[128];
    bool req_lost[128];
    uint16_t req_cw[128]; /* the controlword of each request */
    bool hold_tx;       /* the controller reports no request transmitted */
    uint32_t hold_id;   /* this request is never reported transmitted (the others are) */
    bool cached;        /* the statusword that the drive shows carries an OLD receipt time */
    uint64_t cached_us;
    uint32_t session;   /* the drive's session */
    bool refuse_zero;   /* the zero targets are refused */
} sim_t;

static sim_t sim;
static oamr_motion_t m;
static oamr_motion_inputs_t in;

static bool sim_cw(void *ctx, uint16_t cw) {
    (void)ctx;
    if (!sim.accept_cw) {
        return false;
    }
    if (sim.n_cw < 64u) {
        sim.cw[sim.n_cw] = cw;
        sim.cw_us[sim.n_cw] = sim.now;
        sim.n_cw++;
    }
    if (sim.next_req < 127u) {
        sim.next_req++;
        sim.last_req = sim.next_req;
        sim.req_enq[sim.last_req] = sim.now;
        sim.req_cw[sim.last_req] = cw;
    }
    if (sim.drive_follows) {
        switch (cw) {
        case OAMR_CW_SHUTDOWN:
            sim.statusword = 0x0031u;
            break;
        case OAMR_CW_SWITCH_ON:
            sim.statusword = 0x0033u;
            break;
        case OAMR_CW_ENABLE_OPERATION:
            sim.statusword = 0x0037u;
            break;
        case OAMR_CW_DISABLE_VOLTAGE:
            if (sim.statusword != 0x0018u) {
                sim.statusword = 0x0050u; /* a drive in "fault" ignores it */
            }
            break;
        case OAMR_CW_QUICK_STOP:
            if (sim.statusword == 0x0037u) {
                sim.statusword = sim.quick_stop_ends_disabled ? 0x0050u : 0x0017u; /* transition 11, then (option code 605Ah) 12 by itself or not */
            }
            break;
        case OAMR_CW_FAULT_RESET:
            if (sim.statusword == 0x0018u && sim.fault_reset_works) {
                sim.statusword = 0x0050u; /* transition 15 */
            }
            break;
        default:
            break;
        }
    }
    return true;
}

static bool sim_zero(void *ctx) {
    (void)ctx;
    if (sim.refuse_zero) {
        return false;
    }
    sim.zero_targets++;
    return true;
}

static uint32_t sim_last_req(void *ctx) {
    (void)ctx;
    return sim.last_req;
}

static oamr_motion_tx_t sim_tx(void *ctx, uint32_t id, uint64_t *tx_us) {
    (void)ctx;
    if (id == 0u || id >= 128u || sim.req_lost[id]) {
        return OAMR_MOTION_TX_LOST;
    }
    if (sim.req_tx[id] != 0u) {
        *tx_us = sim.req_tx[id];
        return OAMR_MOTION_TX_DONE;
    }
    return OAMR_MOTION_TX_PENDING;
}

static const oamr_motion_config_t cfg = {200u * MS, 400u * MS, 100u * MS};

static void healthy(void) {
    (void)memset(&in, 0, sizeof(in));
    in.y32 = OAMR_Y32_STATE_CLOSED;
    in.host_alive = true;
    in.cmd_fresh = true;
    in.readback_match = true;
    in.rulings_approved = true;
    in.zlac_hb_alive = true;
    in.feedback_valid = true;
    in.statusword_valid = true;
    in.bus_ok = true;
    in.config_ok = true;
    in.drive_configured = true;
    in.wheels_stopped = true;
}

static void setup(void) {
    const oamr_motion_ops_t ops = {sim_cw, sim_zero, NULL, sim_last_req, sim_tx};
    (void)memset(&sim, 0, sizeof(sim));
    sim.accept_cw = true;
    sim.drive_follows = true;
    sim.fault_reset_works = true;
    sim.statusword = 0x0050u; /* switch on disabled */
    sim.now = 1000u * MS;
    oamr_motion_init(&m, &cfg, &ops);
    healthy();
}

/* One pass: the time advances by dt_ms, the inputs get the drive's statusword and the edge given. */
static void pass(unsigned dt_ms, bool edge) {
    uint32_t id;
    sim.now += (uint64_t)dt_ms * MS;
    /* The poll of the controller of this pass: a request accepted before is reported transmitted now (an upper bound of its transmission). The statusword of the drive is
     * received after that poll (500 us later) unless the test says it is an old one. */
    for (id = 1u; id <= sim.next_req && id < 128u; ++id) {
        if (sim.req_tx[id] == 0u && !sim.req_lost[id] && !sim.hold_tx && id != sim.hold_id && sim.req_enq[id] < sim.now) {
            sim.req_tx[id] = sim.now;
        }
    }
    in.now_us = sim.now;
    in.statusword = sim.statusword;
    in.statusword_valid = true;
    in.statusword_us = sim.cached ? sim.cached_us : sim.now + 500u;
    in.drive_session = sim.session;
    in.enable_edge = edge;
    oamr_motion_tick(&m, &in);
}

static void enable_to_enabled(void) {
    unsigned i;
    pass(1u, true);
    for (i = 0; i < 20u && m.state != OAMR_MOTION_ENABLED; ++i) {
        pass(5u, false);
    }
}

static void test_the_cia402_patterns(void) {
    CHECK(oamr_cia402_decode(0x0050u) == OAMR_CIA402_SWITCH_ON_DISABLED);
    CHECK(oamr_cia402_decode(0x0040u) == OAMR_CIA402_SWITCH_ON_DISABLED);
    CHECK(oamr_cia402_decode(0x0031u) == OAMR_CIA402_READY_TO_SWITCH_ON);
    CHECK(oamr_cia402_decode(0x0033u) == OAMR_CIA402_SWITCHED_ON);
    CHECK(oamr_cia402_decode(0x0037u) == OAMR_CIA402_OPERATION_ENABLED);
    CHECK(oamr_cia402_decode(0x0017u) == OAMR_CIA402_QUICK_STOP_ACTIVE);
    CHECK(oamr_cia402_decode(0x0018u) == OAMR_CIA402_FAULT);
    CHECK(oamr_cia402_decode(0x001Fu) == OAMR_CIA402_FAULT_REACTION_ACTIVE);
    CHECK(oamr_cia402_decode(0x0000u) == OAMR_CIA402_NOT_READY);
    CHECK(oamr_cia402_decode(0x0002u) == OAMR_CIA402_UNKNOWN);
}

static void test_boot_is_disabled_and_sends_nothing(void) {
    unsigned i;
    setup();
    CHECK(m.state == OAMR_MOTION_DISABLED && m.cause == OAMR_STOP_BOOT);
    for (i = 0; i < 100u; ++i) {
        pass(10u, false); /* everything healthy, no request: nothing happens */
    }
    CHECK(m.state == OAMR_MOTION_DISABLED);
    CHECK(sim.n_cw == 0u && sim.zero_targets == 0u);
    CHECK(!oamr_motion_permit(&m));
}

static void test_the_full_enable_path_is_the_cia402_sequence(void) {
    setup();
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLING);
    CHECK(sim.n_cw == 1u && sim.cw[0] == OAMR_CW_SHUTDOWN);
    CHECK(!oamr_motion_permit(&m)); /* not before the drive says "operation enabled" */
    pass(5u, false);
    CHECK(sim.n_cw == 2u && sim.cw[1] == OAMR_CW_SWITCH_ON);
    pass(5u, false);
    CHECK(sim.n_cw == 3u && sim.cw[2] == OAMR_CW_ENABLE_OPERATION);
    CHECK(m.state == OAMR_MOTION_ENABLING);
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_ENABLED);
    CHECK(oamr_motion_permit(&m));
    CHECK(sim.n_cw == 3u); /* nothing else */
    CHECK(m.enables_accepted == 1u && m.enables_rejected == 0u);
}

static void test_the_enable_waits_for_the_drive_and_times_out(void) {
    setup();
    sim.drive_follows = false; /* the drive ignores the controlwords */
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLING && sim.n_cw == 1u);
    pass(150u, false);
    CHECK(m.state == OAMR_MOTION_ENABLING); /* 150 ms of 200 */
    pass(60u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.cause == OAMR_STOP_ENABLE_FAILED);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
    CHECK(m.stops[OAMR_STOP_ENABLE_FAILED] == 1u);
}

static void refused_with(uint32_t reason, void (*breaker)(void)) {
    unsigned i;
    setup();
    breaker();
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED);
    CHECK((m.last_reject & reason) == reason);
    CHECK(m.enables_rejected == 1u && sim.n_cw == 0u);
    /* The request is consumed: the condition coming back enables nothing. */
    healthy();
    for (i = 0; i < 50u; ++i) {
        pass(10u, false);
    }
    CHECK(m.state == OAMR_MOTION_DISABLED && sim.n_cw == 0u);
    /* A NEW request now works. */
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLING);
}

static void b_y32(void) { in.y32 = OAMR_Y32_STATE_OPEN; }
static void b_y32_unknown(void) { in.y32 = OAMR_Y32_STATE_UNKNOWN; }
static void b_rulings(void) { in.rulings_approved = false; }
static void b_readback(void) { in.readback_match = false; }
static void b_zlac(void) { in.zlac_hb_alive = false; }
static void b_feedback(void) { in.feedback_valid = false; }
static void b_host(void) { in.host_alive = false; }
static void b_cmd(void) { in.cmd_fresh = false; }
static void b_config(void) { in.config_ok = false; }
static void b_unconfigured(void) { in.drive_configured = false; }
static void b_bus(void) { in.bus_ok = false; }
static void b_fault(void) { in.drive_fault = true; }

static void test_an_enable_request_with_a_missing_condition_is_refused_and_consumed(void) {
    refused_with(OAMR_REJECT_Y32, b_y32);
    refused_with(OAMR_REJECT_Y32, b_y32_unknown);
    refused_with(OAMR_REJECT_RULINGS, b_rulings);
    refused_with(OAMR_REJECT_READBACK, b_readback);
    refused_with(OAMR_REJECT_ZLAC_HEARTBEAT, b_zlac);
    refused_with(OAMR_REJECT_FEEDBACK, b_feedback);
    refused_with(OAMR_REJECT_HOST_HEARTBEAT, b_host);
    refused_with(OAMR_REJECT_NO_COMMAND, b_cmd);
    refused_with(OAMR_REJECT_CONFIG, b_config);
    refused_with(OAMR_REJECT_NOT_CONFIGURED, b_unconfigured);
    refused_with(OAMR_REJECT_BUS, b_bus);
    refused_with(OAMR_REJECT_DRIVE_STATE, b_fault);
}

static void test_a_drive_that_is_not_in_switch_on_disabled_refuses(void) {
    setup();
    sim.statusword = 0x0018u; /* fault */
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_DRIVE_STATE) != 0u);
    setup();
    sim.statusword = 0x0037u; /* already operation enabled: not ours to take over */
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_DRIVE_STATE) != 0u);
}

/* The drive is operation enabled and healthy: one cause, the response, and no way back without a new request. */
static void stop_case(void (*breaker)(void), oamr_stop_cause_t cause, bool immediate) {
    uint64_t t_cause;
    unsigned i;
    unsigned cw_before;

    setup();
    enable_to_enabled();
    CHECK(m.state == OAMR_MOTION_ENABLED);
    cw_before = sim.n_cw;
    breaker();
    sim.now += 3u * MS;
    t_cause = sim.now + MS; /* the pass in which the cause is seen */
    pass(1u, false);
    CHECK(m.cause == cause);
    CHECK(m.stops[cause] == 1u);
    CHECK(oamr_stop_type(cause) == (immediate ? OAMR_STOP_TYPE_DISABLE_VOLTAGE : OAMR_STOP_TYPE_QUICK_STOP));
    if (immediate) {
        CHECK(m.stop_type == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
        /* The first frame of the stop sequence is the disable controlword, sent in the pass that sees the cause, and the zero targets follow. */
        CHECK(sim.n_cw == cw_before + 1u && sim.cw[cw_before] == OAMR_CW_DISABLE_VOLTAGE);
        CHECK(sim.cw_us[cw_before] == t_cause);
        CHECK(m.first_frame_us == t_cause);
        CHECK(sim.zero_targets >= 1u);
        CHECK(!oamr_motion_permit(&m));
    } else {
        /* A quick stop: the first frame is the quick-stop controlword in the pass of the cause, the zero targets follow, the drive shows "quick stop active". */
        CHECK(m.state == OAMR_MOTION_STOPPING);
        CHECK(!oamr_motion_permit(&m) && oamr_motion_force_zero_command(&m)); /* the permit is withdrawn and the command is zero while the drive brakes */
        CHECK(sim.n_cw == cw_before + 1u && sim.cw[cw_before] == OAMR_CW_QUICK_STOP);
        CHECK(sim.cw_us[cw_before] == t_cause && m.first_frame_us == t_cause);
        CHECK(sim.zero_targets >= 1u);
        CHECK(m.stop_type == OAMR_STOP_TYPE_QUICK_STOP && m.quick_stops_sent == 1u);
        CHECK(sim.statusword == 0x0017u);
        pass(30u, false);
        CHECK(m.state == OAMR_MOTION_STOPPING && sim.n_cw == cw_before + 1u); /* braking: no second frame while the drive follows */
        in.wheels_stopped = true;
        pass(10u, false);
        CHECK(sim.n_cw == cw_before + 2u && sim.cw[cw_before + 1u] == OAMR_CW_DISABLE_VOLTAGE); /* standstill: transition 12 */
        CHECK(m.first_frame_us == t_cause); /* the first frame stays the quick stop */
    }
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED);
    CHECK(!oamr_motion_permit(&m));
    /* Everything healthy again, for as long as you like: nothing re-enables. */
    healthy();
    for (i = 0; i < 400u; ++i) {
        pass(10u, false);
    }
    CHECK(m.state == OAMR_MOTION_DISABLED);
    CHECK(m.enables_accepted == 1u);
    if (cause == OAMR_STOP_DRIVE_FAULT) {
        /* A drive fault is latched: an enable is refused until the deliberate fault reset (owner, 18 Dec). */
        pass(1u, true);
        CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_FAULT_LATCHED) != 0u);
        in.fault_reset_edge = true;
        pass(1u, false);
        in.fault_reset_edge = false;
        pass(5u, false);
        CHECK(!m.fault_latched && m.state == OAMR_MOTION_DISABLED && m.enables_accepted == 1u);
    }
    /* Only a new request, with every condition true, does. */
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLING && m.enables_accepted == 2u);
}

static void c_y32(void) { in.y32 = OAMR_Y32_STATE_OPEN; }
static void c_y32_unknown(void) { in.y32 = OAMR_Y32_STATE_UNKNOWN; }
static void c_zlac(void) { in.zlac_hb_alive = false; }
static void c_host(void) { in.host_alive = false; in.wheels_stopped = false; }
static void c_cmd(void) { in.cmd_fresh = false; in.wheels_stopped = false; }
static void c_fault(void) { in.drive_fault = true; }
static void c_readback(void) { in.readback_match = false; }
static void c_feedback(void) { in.feedback_valid = false; }
static void c_bus(void) { in.bus_ok = false; }
static void c_permit(void) { in.permit_denied = true; in.wheels_stopped = false; }
static void c_battery(void) { in.battery_inhibit = true; in.wheels_stopped = false; }

static void test_every_stop_cause_has_its_response_and_nothing_re_enables(void) {
    stop_case(c_y32, OAMR_STOP_Y32, true);
    stop_case(c_y32_unknown, OAMR_STOP_Y32, true);
    stop_case(c_zlac, OAMR_STOP_ZLAC_HEARTBEAT, true);
    stop_case(c_fault, OAMR_STOP_DRIVE_FAULT, true);
    stop_case(c_readback, OAMR_STOP_READBACK, true);
    stop_case(c_feedback, OAMR_STOP_FEEDBACK, true);
    stop_case(c_bus, OAMR_STOP_BUS, true);
    stop_case(c_host, OAMR_STOP_HOST_HEARTBEAT, false);
    stop_case(c_cmd, OAMR_STOP_CMD_VEL_STALE, false);
    stop_case(c_permit, OAMR_STOP_PERMIT_DENIED, false);
    stop_case(c_battery, OAMR_STOP_BATTERY, false);
}

static void test_the_stop_type_table_is_the_owners(void) {
    /* Owner, 18 Dec: QUICK STOP for the controlled causes (stale /cmd_vel, host heartbeat, permit denied, FW-6); DISABLE VOLTAGE for a drive fault, a read-back
     * mismatch and power loss (the drive's heartbeat), and the Y32 frame stays 0x0000. The three not named by the owner are disable voltage. */
    CHECK(oamr_stop_type(OAMR_STOP_CMD_VEL_STALE) == OAMR_STOP_TYPE_QUICK_STOP);
    CHECK(oamr_stop_type(OAMR_STOP_HOST_HEARTBEAT) == OAMR_STOP_TYPE_QUICK_STOP);
    CHECK(oamr_stop_type(OAMR_STOP_PERMIT_DENIED) == OAMR_STOP_TYPE_QUICK_STOP);
    CHECK(oamr_stop_type(OAMR_STOP_BATTERY) == OAMR_STOP_TYPE_QUICK_STOP);
    CHECK(oamr_stop_type(OAMR_STOP_DRIVE_FAULT) == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(oamr_stop_type(OAMR_STOP_READBACK) == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(oamr_stop_type(OAMR_STOP_ZLAC_HEARTBEAT) == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(oamr_stop_type(OAMR_STOP_Y32) == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(oamr_stop_type(OAMR_STOP_FEEDBACK) == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(oamr_stop_type(OAMR_STOP_BUS) == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(oamr_stop_type(OAMR_STOP_ENABLE_FAILED) == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(oamr_stop_type(OAMR_STOP_NONE) == OAMR_STOP_TYPE_NONE && oamr_stop_type(OAMR_STOP_BOOT) == OAMR_STOP_TYPE_NONE);
    CHECK(OAMR_CW_QUICK_STOP == 0x0002u && OAMR_CW_FAULT_RESET == 0x0080u); /* CiA 402: bit 2 low with bit 1 high; bit 7 */
    CHECK(OAMR_STOP_COUNT == 13);
}

static void test_the_confirmation_by_the_drive_is_a_time_of_its_own(void) {
    uint64_t t_cause;
    uint32_t episode;
    setup();
    enable_to_enabled();
    sim.drive_follows = false; /* the drive does not react at once: it keeps showing operation enabled */
    in.cmd_fresh = false;
    in.wheels_stopped = false;
    pass(1u, false);
    t_cause = m.first_frame_us; /* the REQUEST of the first frame (the enqueue) */
    episode = m.stop_episode;
    CHECK(t_cause != 0u && m.confirm_us == 0u && m.stop_tx_us == 0u); /* no transmission reported yet, no confirmation */
    pass(30u, false);
    CHECK(m.confirm_us == 0u && m.stop_tx_us != 0u && m.stop_tx_us >= t_cause); /* it went out, and the statusword still shows operation enabled */
    sim.statusword = 0x0017u; /* the drive reaches quick stop active 40 ms later */
    pass(10u, false);
    CHECK(m.confirm_us == sim.now + 500u && m.confirm_us > m.stop_tx_us && m.confirm_us >= t_cause + 40u * MS); /* the RECEIPT time of the statusword: its own time, later than the request and the transmission */
    CHECK(m.first_frame_us == t_cause && m.stop_cw_us == t_cause && m.confirm_block == OAMR_CONFIRM_NONE);
    CHECK(m.stop_us <= m.first_frame_us && m.first_frame_us <= m.stop_tx_us && m.stop_tx_us < m.confirm_us); /* decision, enqueue, transmission, confirmation in that order */
    /* a new stop starts a new record */
    sim.statusword = 0x0050u;
    sim.drive_follows = true;
    in.wheels_stopped = true;
    pass(200u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED);
    in.cmd_fresh = true;
    enable_to_enabled();
    in.host_alive = false;
    pass(1u, false);
    CHECK(m.stop_episode == episode + 1u && (m.confirm_us == 0u || m.confirm_us > t_cause));
}

static void test_a_drive_that_restarts_after_the_stop_does_not_confirm_it(void) {
    setup();
    enable_to_enabled();
    in.readback_match = false; /* a read-back mismatch: an immediate stop, and the drive restarts */
    in.wheels_stopped = false;
    sim.drive_follows = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.first_frame_us != 0u && m.confirm_us == 0u);
    sim.statusword = 0x0000u; /* the drive shows "not ready to switch on" */
    pass(5u, false);
    /* The supervisor is disabled (the drive is not enabled), but a restart is not the answer to our command: no confirmation, and the record says why. */
    CHECK(m.state == OAMR_MOTION_DISABLED && m.confirm_us == 0u && m.disable_confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_INDEPENDENT_STATE);
    in.readback_match = true;
}

static void test_a_new_drive_session_between_the_request_and_the_statusword_does_not_confirm(void) {
    setup();
    enable_to_enabled();
    in.y32 = OAMR_Y32_STATE_OPEN;
    sim.drive_follows = false;
    pass(1u, false);
    CHECK(m.first_frame_us != 0u && m.confirm_us == 0u);
    sim.session += 1u; /* the drive started again (a boot-up) ... */
    sim.statusword = 0x0050u; /* ... and shows switch on disabled */
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED && m.confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_SESSION_CHANGED);
}

static void test_a_statusword_received_before_the_transmission_does_not_confirm(void) {
    unsigned i;
    setup();
    enable_to_enabled();
    in.y32 = OAMR_Y32_STATE_OPEN; /* an immediate stop: the disable voltage */
    sim.hold_tx = true;
    pass(1u, false);
    CHECK(m.first_frame_us != 0u && m.state == OAMR_MOTION_DISABLING);
    /* The drive shows switch on disabled and its frames are fresh, but the controller has not reported the request transmitted: nothing can be an answer to it. */
    for (i = 0u; i < 10u; ++i) {
        sim.statusword = 0x0050u;
        pass(3u, false);
    }
    CHECK(m.confirm_us == 0u && m.stop_tx_us == 0u && m.confirm_block == OAMR_CONFIRM_NONE && m.state == OAMR_MOTION_DISABLED);
    /* The request is reported transmitted, and the statusword that is shown is an old one (received before): still nothing. */
    sim.hold_tx = false;
    sim.cached = true;
    sim.cached_us = sim.now;
    pass(3u, false);
    CHECK(m.stop_tx_us != 0u && m.stop_tx_us > sim.cached_us && m.confirm_us == 0u);
    pass(3u, false);
    CHECK(m.confirm_us == 0u);
    /* A statusword received after the transmission confirms, at its own time. */
    sim.cached = false;
    pass(3u, false);
    CHECK(m.confirm_us == sim.now + 500u && m.confirm_us > m.stop_tx_us && m.disable_confirm_us == m.confirm_us);
}

static void test_a_stop_frame_that_was_never_transmitted_does_not_confirm_and_its_retry_does(void) {
    setup();
    enable_to_enabled();
    in.y32 = OAMR_Y32_STATE_OPEN;
    sim.drive_follows = false; /* the drive keeps showing operation enabled while nothing reaches it */
    pass(1u, false);
    CHECK(m.first_frame_us != 0u && sim.last_req == sim.next_req);
    sim.req_lost[sim.last_req] = true; /* cancelled, or finished with no flag */
    pass(10u, false);
    CHECK(m.confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_NO_TX_EVIDENCE);
    sim.statusword = 0x0050u; /* a matching statusword now proves nothing about that request */
    pass(5u, false);
    CHECK(m.confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_NO_TX_EVIDENCE);
    /* The disable is repeated while the supervisor is not confirmed: here the drive is already disabled and the supervisor is DISABLED, so no retry is made; the evidence is not invented. */
    CHECK(m.state == OAMR_MOTION_DISABLED);
}

static void test_the_retry_of_a_lost_stop_frame_is_followed_and_confirms(void) {
    setup();
    enable_to_enabled();
    in.y32 = OAMR_Y32_STATE_OPEN;
    sim.drive_follows = false;
    pass(1u, false);
    sim.req_lost[sim.last_req] = true;
    pass(10u, false);
    CHECK(m.confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_NO_TX_EVIDENCE && m.state == OAMR_MOTION_DISABLING);
    pass(100u, false); /* the disable controlword is sent again: a new request that is followed */
    CHECK(m.confirm_block == OAMR_CONFIRM_NONE && m.disables_unconfirmed >= 1u);
    pass(5u, false); /* the retry is reported transmitted */
    CHECK(m.stop_tx_us != 0u && m.confirm_us == 0u);
    sim.statusword = 0x0050u;
    pass(5u, false);
    CHECK(m.confirm_us == sim.now + 500u && m.confirm_us > m.stop_tx_us);
}

static void test_a_later_request_of_the_same_command_does_not_stand_in_for_the_one_that_is_followed(void) {
    setup();
    enable_to_enabled();
    in.y32 = OAMR_Y32_STATE_OPEN;
    sim.drive_follows = false;
    pass(1u, false);
    sim.hold_id = sim.last_req; /* the first request is never reported transmitted (it is still in the FIFO) */
    pass(100u, false);          /* the retry is due, but the first request is still queued: the retry is not queued behind it (round 5, "TX capacity") ... */
    pass(5u, false);
    CHECK(sim.next_req == sim.last_req && sim.req_tx[sim.last_req] == 0u && m.confirm_us == 0u); /* ... so there is no second request that could stand in for the first */
    sim.statusword = 0x0050u; /* the drive shows what a disable gives: nothing was transmitted to cause it */
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED && m.confirm_us == 0u && m.stop_tx_us == 0u && m.confirm_block == OAMR_CONFIRM_NONE);
}

static void test_a_wrong_state_does_not_confirm(void) {
    /* the quick stop that the drive ends by itself (switch on disabled): not quick stop active */
    setup();
    sim.quick_stop_ends_disabled = true;
    enable_to_enabled();
    in.cmd_fresh = false;
    in.wheels_stopped = false;
    pass(1u, false);
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED && m.confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_INDEPENDENT_STATE);
    /* the disable voltage that the drive does not obey (it still shows operation enabled) */
    setup();
    enable_to_enabled();
    in.y32 = OAMR_Y32_STATE_OPEN;
    sim.drive_follows = false;
    pass(1u, false);
    pass(30u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.stop_tx_us != 0u && m.confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_NONE);
    /* the disable voltage and a drive in fault */
    sim.statusword = 0x0018u;
    pass(5u, false);
    CHECK(m.confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_INDEPENDENT_STATE);
}

static void test_the_matching_response_confirms_and_the_two_milestones_of_a_controlled_stop_are_apart(void) {
    setup();
    enable_to_enabled();
    in.cmd_fresh = false; /* a controlled stop: the quick stop first */
    in.wheels_stopped = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING && sim.cw[sim.n_cw - 1u] == OAMR_CW_QUICK_STOP);
    pass(5u, false); /* the quick stop was transmitted; the drive shows quick stop active */
    CHECK(m.confirm_us == sim.now + 500u && m.disable_confirm_us == 0u && m.disable_cw_us == 0u && m.stop_tx_us != 0u);
    {
        const uint64_t quick_stop_confirmed = m.confirm_us;

        in.wheels_stopped = true; /* standstill: the final disable */
        pass(5u, false);
        CHECK(m.disable_cw_us == sim.now && m.state == OAMR_MOTION_DISABLING);
        pass(5u, false);
        CHECK(m.state == OAMR_MOTION_DISABLED);
        CHECK(m.disable_tx_us >= m.disable_cw_us && m.disable_confirm_us == sim.now + 500u && m.disable_confirm_us > m.disable_tx_us);
        CHECK(m.confirm_us == quick_stop_confirmed && m.disable_confirm_us > m.confirm_us); /* two milestones, two times */
    }
    CHECK(m.confirm_block == OAMR_CONFIRM_NONE && m.disable_block == OAMR_CONFIRM_NONE);
}

static void test_a_fault_that_caused_the_stop_is_not_a_confirmation(void) {
    unsigned i;
    setup();
    enable_to_enabled();
    sim.statusword = 0x0018u; /* the drive faults by itself: the cause of the stop and the cached state */
    pass(1u, false);
    CHECK(m.first_frame_us != 0u && m.confirm_us == 0u);
    for (i = 0u; i < 10u; ++i) {
        pass(10u, false);
    }
    CHECK(m.confirm_us == 0u && m.disable_confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_INDEPENDENT_STATE); /* the old behaviour recorded confirm_us == first_frame_us here */
    /* neither send operation available, a cached fault: nothing was sent and nothing is confirmed (the old behaviour made the next pass a confirmation) */
    setup();
    enable_to_enabled();
    sim.accept_cw = false;
    sim.refuse_zero = true;
    sim.statusword = 0x0018u;
    pass(1u, false);
    pass(1u, false);
    CHECK(m.first_frame_us == 0u && m.confirm_us == 0u && m.state == OAMR_MOTION_DISABLED);
}

static void test_a_supervisor_without_transmission_evidence_never_confirms(void) {
    const oamr_motion_ops_t ops = {sim_cw, sim_zero, NULL, NULL, NULL};
    setup();
    oamr_motion_init(&m, &cfg, &ops);
    enable_to_enabled();
    in.y32 = OAMR_Y32_STATE_OPEN;
    pass(1u, false);
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED && m.confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_NO_TX_EVIDENCE);
}

static void test_a_quick_stop_that_the_drive_ends_by_itself_leaves_the_supervisor_disabled(void) {
    setup();
    sim.quick_stop_ends_disabled = true; /* option code 605Ah: slow down and go to "switch on disabled" */
    enable_to_enabled();
    in.cmd_fresh = false;
    in.wheels_stopped = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING && sim.cw[sim.n_cw - 1u] == OAMR_CW_QUICK_STOP);
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED && m.cause == OAMR_STOP_CMD_VEL_STALE);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_QUICK_STOP); /* no disable voltage was needed */
}

static void test_a_quick_stop_that_the_drive_does_not_follow_is_repeated_then_disabled(void) {
    unsigned i;
    unsigned before;
    setup();
    enable_to_enabled();
    sim.drive_follows = false; /* the drive ignores the controlwords: it stays operation enabled */
    sim.statusword = 0x0037u;
    in.host_alive = false;
    in.wheels_stopped = false;
    pass(1u, false);
    before = sim.n_cw;
    CHECK(m.state == OAMR_MOTION_STOPPING && sim.cw[before - 1u] == OAMR_CW_QUICK_STOP);
    for (i = 0; i < 3u; ++i) {
        pass(100u, false);
    }
    CHECK(m.quick_stops_repeated >= 2u && sim.cw[sim.n_cw - 1u] == OAMR_CW_QUICK_STOP);
    pass(150u, false); /* the ramp limit */
    CHECK(m.state == OAMR_MOTION_DISABLING && sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static void test_a_quick_stop_frame_that_the_controller_refused_is_sent_again(void) {
    setup();
    enable_to_enabled();
    sim.accept_cw = false;
    in.cmd_fresh = false;
    in.wheels_stopped = true; /* standstill alone must not disable before the quick stop frame went out */
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING && m.qs_pending && sim.zero_targets >= 1u);
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING); /* still waiting for the controller */
    sim.accept_cw = true;
    pass(1u, false);
    /* the quick stop first, and at the standstill the disable voltage after it (transition 12), in this order */
    CHECK(sim.n_cw >= 2u && sim.cw[sim.n_cw - 2u] == OAMR_CW_QUICK_STOP && sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE && !m.qs_pending);
}

static void test_an_immediate_cause_during_a_quick_stop_changes_the_type(void) {
    setup();
    enable_to_enabled();
    in.cmd_fresh = false;
    in.wheels_stopped = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING && m.stop_type == OAMR_STOP_TYPE_QUICK_STOP);
    in.zlac_hb_alive = false; /* the drive lost its power */
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.cause == OAMR_STOP_ZLAC_HEARTBEAT && m.stop_type == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static void test_a_quick_stop_cause_while_enabling_is_a_disable_voltage(void) {
    setup();
    pass(1u, true);
    in.battery_inhibit = true;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.cause == OAMR_STOP_BATTERY && m.stop_type == OAMR_STOP_TYPE_DISABLE_VOLTAGE);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static void test_a_battery_or_permit_inhibit_refuses_the_enable_and_nothing_restarts(void) {
    unsigned i;
    setup();
    in.battery_inhibit = true;
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_BATTERY) != 0u && sim.n_cw == 0u);
    in.battery_inhibit = false;
    in.permit_denied = true;
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_PERMIT) != 0u && sim.n_cw == 0u);
    in.permit_denied = false;
    /* The battery goes low while moving, the robot quick-stops, the battery recovers: no motion until a fresh request. */
    enable_to_enabled();
    in.battery_inhibit = true;
    in.wheels_stopped = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING && m.cause == OAMR_STOP_BATTERY);
    in.wheels_stopped = true;
    for (i = 0; i < 5u; ++i) {
        pass(10u, false);
    }
    CHECK(m.state == OAMR_MOTION_DISABLED);
    pass(1u, true); /* a request while it is still low: refused and consumed */
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_BATTERY) != 0u);
    in.battery_inhibit = false; /* the battery recovers */
    for (i = 0; i < 300u; ++i) {
        pass(10u, false);
    }
    CHECK(m.state == OAMR_MOTION_DISABLED); /* no automatic restart */
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLING); /* a fresh enable works */
}

static void test_a_permit_denied_while_enabled_is_a_quick_stop(void) {
    setup();
    enable_to_enabled();
    in.permit_denied = true;
    in.wheels_stopped = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING && m.cause == OAMR_STOP_PERMIT_DENIED);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_QUICK_STOP);
}

/* ---- the fault latch and the fault reset (owner, 18 Dec: an enable NEVER resets a drive fault) ---------------------------------------------------------- */

static void fault_pass(unsigned dt_ms, bool enable_edge, bool reset_edge) {
    in.fault_reset_edge = reset_edge;
    pass(dt_ms, enable_edge);
    in.fault_reset_edge = false;
}

static void make_a_latched_fault(void) {
    setup();
    enable_to_enabled();
    sim.statusword = 0x0018u; /* the drive faults by itself */
    pass(1u, false);
    CHECK(m.cause == OAMR_STOP_DRIVE_FAULT && m.fault_latched);
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED);
}

static void test_an_enable_with_a_latched_fault_is_refused_and_does_not_reset_it(void) {
    unsigned n;
    make_a_latched_fault();
    n = sim.n_cw;
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_FAULT_LATCHED) != 0u);
    CHECK(sim.n_cw == n && sim.statusword == 0x0018u); /* no controlword at all: the enable did not touch the fault */
    CHECK(m.fault_latched && m.fault_resets_done == 0u);
    /* The drive recovers by itself (the statusword shows switch on disabled): the latch is the supervisor's own memory, an enable is still refused. */
    sim.statusword = 0x0050u;
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_FAULT_LATCHED) != 0u && sim.n_cw == n);
}

static void test_a_fault_reset_clears_the_fault_and_a_fresh_enable_works(void) {
    make_a_latched_fault();
    fault_pass(1u, false, true);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_FAULT_RESET); /* bit 7: transition 15 */
    CHECK(m.state == OAMR_MOTION_DISABLED);
    pass(5u, false);
    CHECK(!m.fault_latched && m.fault_resets_done == 1u && sim.statusword == 0x0050u);
    CHECK(m.state == OAMR_MOTION_DISABLED); /* a reset enables nothing */
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLING && m.enables_accepted == 2u); /* the fresh enable */
}

static void test_a_held_fault_reset_counter_does_nothing(void) {
    unsigned i;
    unsigned n;
    make_a_latched_fault();
    n = sim.n_cw;
    for (i = 0; i < 50u; ++i) {
        pass(10u, false); /* the counter is held: the board gives no edge */
    }
    CHECK(sim.n_cw == n && m.fault_latched && m.fault_reset_requests == 0u);
}

static void test_a_fault_reset_that_the_drive_does_not_follow_leaves_the_fault_latched(void) {
    make_a_latched_fault();
    sim.fault_reset_works = false;
    fault_pass(1u, false, true);
    CHECK(m.fr_pending);
    pass(150u, false);
    CHECK(m.fr_pending);
    pass(100u, false); /* the step timeout */
    CHECK(!m.fr_pending && m.fault_latched && m.fault_resets_failed == 1u);
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_FAULT_LATCHED) != 0u);
}

static void test_a_fault_reset_in_the_wrong_place_is_refused_or_ignored(void) {
    unsigned n;
    make_a_latched_fault();
    in.bus_ok = false;
    n = sim.n_cw;
    fault_pass(1u, false, true);
    CHECK(sim.n_cw == n && m.fault_resets_refused == 1u && (m.last_fault_reset_reject & OAMR_REJECT_BUS) != 0u && m.fault_latched);
    in.bus_ok = true;
    in.zlac_hb_alive = false;
    fault_pass(1u, false, true);
    CHECK(sim.n_cw == n && m.fault_resets_refused == 2u && (m.last_fault_reset_reject & OAMR_REJECT_ZLAC_HEARTBEAT) != 0u);
    in.zlac_hb_alive = true;
    /* A fault reset while enabled is ignored: only a disabled supervisor takes it. */
    setup();
    enable_to_enabled();
    n = sim.n_cw;
    fault_pass(1u, false, true);
    CHECK(m.state == OAMR_MOTION_ENABLED && sim.n_cw == n && m.fault_resets_ignored == 1u);
    /* No fault: nothing to reset. */
    setup();
    fault_pass(1u, false, true);
    CHECK(sim.n_cw == 0u && m.fault_resets_ignored == 1u && m.state == OAMR_MOTION_DISABLED);
}

/* ---- EMCY (owner, 18 Dec, interim): a fault reset request is refused and consumed while an EMCY is active -------------------------------------------- */

static void emcy(bool on) {
    in.emcy_active = on;
    in.drive_fault = on; /* the board reports an EMCY also as a drive fault */
}

static void test_a_fault_reset_with_an_active_emcy_is_refused_and_consumed(void) {
    unsigned i;
    unsigned n;
    make_a_latched_fault();
    emcy(true);
    n = sim.n_cw;
    fault_pass(1u, false, true);
    CHECK(sim.n_cw == n); /* no 0x0080 */
    CHECK(m.fault_latched && !m.fr_pending && m.fault_resets_done == 0u && m.fault_resets_refused == 1u);
    CHECK((m.last_fault_reset_reject & OAMR_REJECT_EMCY_ACTIVE) != 0u);
    CHECK(sim.statusword == 0x0018u);
    /* The EMCY clears. The refused request is consumed: nothing happens without a fresh one, and the enable is still refused for the latch. */
    emcy(false);
    for (i = 0; i < 50u; ++i) {
        pass(10u, false);
    }
    CHECK(sim.n_cw == n && m.fault_latched && m.fault_resets_done == 0u);
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_FAULT_LATCHED) != 0u && (m.last_reject & OAMR_REJECT_EMCY_ACTIVE) == 0u && sim.n_cw == n);
    /* A fresh reset request: 0x0080, then the fresh switch on disabled with the fault gone, and only then a separate fresh enable. */
    fault_pass(1u, false, true);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_FAULT_RESET);
    pass(5u, false);
    CHECK(!m.fault_latched && m.fault_resets_done == 1u && m.state == OAMR_MOTION_DISABLED && m.enables_accepted == 1u);
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLING && m.enables_accepted == 2u);
}

static void test_a_fault_reset_with_an_active_emcy_does_not_clear_the_latch_of_a_recovered_drive(void) {
    unsigned n;
    make_a_latched_fault();
    sim.statusword = 0x0050u; /* the drive shows switch on disabled again (a power cycle) but the EMCY is still reported */
    emcy(true);
    n = sim.n_cw;
    fault_pass(1u, false, true);
    CHECK(m.fault_latched && m.fault_resets_done == 0u && m.fault_resets_refused == 1u && sim.n_cw == n);
    CHECK((m.last_fault_reset_reject & OAMR_REJECT_EMCY_ACTIVE) != 0u);
    emcy(false);
    fault_pass(1u, false, true); /* a fresh request with the fault gone clears the supervisor's own memory, with no controlword */
    CHECK(!m.fault_latched && m.fault_resets_done == 1u && sim.n_cw == n);
}

static void test_a_running_fault_reset_does_not_finish_as_a_success_while_the_emcy_persists(void) {
    unsigned n;
    make_a_latched_fault();
    fault_pass(1u, false, true); /* no EMCY at the time of the request: 0x0080 goes out */
    CHECK(m.fr_pending && sim.cw[sim.n_cw - 1u] == OAMR_CW_FAULT_RESET);
    emcy(true); /* the drive shows switch on disabled, but an EMCY is (still) reported */
    pass(5u, false);
    CHECK(!m.fr_pending && m.fault_latched && m.fault_resets_done == 0u && m.fault_resets_failed == 1u);
    CHECK((m.last_fault_reset_reject & OAMR_REJECT_EMCY_ACTIVE) != 0u);
    n = sim.n_cw;
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_FAULT_LATCHED) != 0u && (m.last_reject & OAMR_REJECT_EMCY_ACTIVE) != 0u && sim.n_cw == n);
}

static void test_a_fault_without_an_emcy_is_reset_by_0x0080(void) {
    make_a_latched_fault();
    CHECK(!in.emcy_active);
    fault_pass(1u, false, true);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_FAULT_RESET && m.fr_pending);
    pass(5u, false);
    CHECK(!m.fault_latched && m.fault_resets_done == 1u && m.fault_resets_failed == 0u);
    CHECK((m.last_fault_reset_reject & OAMR_REJECT_EMCY_ACTIVE) == 0u);
}

static void test_a_fault_code_that_persists_after_the_reset_keeps_the_latch(void) {
    make_a_latched_fault();
    in.drive_fault = true; /* a fault code of the drive without an EMCY */
    fault_pass(1u, false, true);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_FAULT_RESET); /* the drive shows the fault state: the reset can be tried */
    pass(5u, false);
    CHECK(m.fault_latched && m.fault_resets_done == 0u && m.fault_resets_failed == 1u && !m.fr_pending);
    CHECK((m.last_fault_reset_reject & OAMR_REJECT_DRIVE_STATE) != 0u && (m.last_fault_reset_reject & OAMR_REJECT_EMCY_ACTIVE) == 0u);
    in.drive_fault = false;
    fault_pass(1u, false, true); /* a fresh request: the drive is in switch on disabled and the fault is gone */
    CHECK(!m.fault_latched && m.fault_resets_done == 1u);
}

static void test_an_enable_with_an_active_emcy_is_refused_with_its_reason(void) {
    setup();
    emcy(true);
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_EMCY_ACTIVE) != 0u && (m.last_reject & OAMR_REJECT_DRIVE_STATE) != 0u && sim.n_cw == 0u);
}

static void test_a_drive_that_faults_while_disabled_is_latched(void) {
    setup();
    pass(1u, false);
    sim.statusword = 0x0018u;
    pass(1u, false);
    CHECK(m.fault_latched);
    sim.statusword = 0x0050u;
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLED && (m.last_reject & OAMR_REJECT_FAULT_LATCHED) != 0u);
    fault_pass(1u, false, true); /* the drive is healthy again: the reset clears the supervisor's latch without a controlword */
    CHECK(!m.fault_latched && m.fault_resets_done == 1u);
}

static void test_a_statusword_fault_stops_at_once_and_a_cleared_fault_does_not_enable(void) {
    unsigned i;
    setup();
    enable_to_enabled();
    sim.statusword = 0x0018u; /* the drive faults by itself */
    pass(1u, false);
    CHECK(m.cause == OAMR_STOP_DRIVE_FAULT && m.state != OAMR_MOTION_ENABLED);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED); /* a fault counts as confirmed: the power stage is off */
    sim.statusword = 0x0050u;
    for (i = 0; i < 100u; ++i) {
        pass(10u, false);
    }
    CHECK(m.state == OAMR_MOTION_DISABLED);
}

static void test_the_drive_leaving_operation_enabled_stops_the_supervisor(void) {
    setup();
    enable_to_enabled();
    sim.statusword = 0x0033u; /* back to switched on by itself */
    pass(1u, false);
    CHECK(m.cause == OAMR_STOP_ENABLE_FAILED);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static void test_the_ramp_has_a_time_limit(void) {
    setup();
    enable_to_enabled();
    in.cmd_fresh = false;
    in.wheels_stopped = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING);
    pass(350u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING); /* 350 ms of 400 */
    pass(60u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING || m.state == OAMR_MOTION_DISABLED);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static void test_an_immediate_cause_during_the_ramp_wins(void) {
    setup();
    enable_to_enabled();
    in.cmd_fresh = false;
    in.wheels_stopped = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING && m.cause == OAMR_STOP_CMD_VEL_STALE);
    in.y32 = OAMR_Y32_STATE_OPEN;
    pass(1u, false);
    CHECK(m.cause == OAMR_STOP_Y32);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static void test_an_unconfirmed_disable_is_repeated_and_blocks_a_new_enable(void) {
    unsigned i;
    unsigned before;
    setup();
    enable_to_enabled();
    sim.drive_follows = false; /* the drive does not follow the disable */
    in.y32 = OAMR_Y32_STATE_OPEN;
    pass(1u, false);
    before = sim.n_cw;
    CHECK(m.state == OAMR_MOTION_DISABLING && sim.cw[before - 1u] == OAMR_CW_DISABLE_VOLTAGE);
    for (i = 0; i < 5u; ++i) {
        pass(100u, false); /* every 100 ms the controlword is sent again */
    }
    CHECK(sim.n_cw >= before + 4u);
    CHECK(m.state == OAMR_MOTION_DISABLING);
    healthy();
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_DISABLING && (m.last_reject & OAMR_REJECT_STOP_UNCONFIRMED) != 0u);
    sim.statusword = 0x0050u; /* now the drive confirms */
    pass(100u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED);
}

static void test_a_controller_that_is_busy_delays_the_first_frame_and_nothing_else(void) {
    setup();
    enable_to_enabled();
    sim.accept_cw = false;
    in.y32 = OAMR_Y32_STATE_OPEN;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.disable_pending);
    CHECK(sim.zero_targets >= 1u); /* the zero targets went out in the pass of the cause */
    CHECK(m.first_frame_us == sim.now);
    sim.accept_cw = true;
    pass(1u, false);
    CHECK(sim.n_cw > 0u && sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED);
}

static void test_a_controlword_that_the_drive_aborts_stops_the_enable(void) {
    setup();
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLING);
    oamr_motion_on_controlword_response(&m, false);
    pass(1u, false);
    CHECK(m.cause == OAMR_STOP_ENABLE_FAILED);
    CHECK(m.cw_aborts == 1u);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static void test_a_condition_lost_while_enabling_stops_without_a_ramp(void) {
    setup();
    pass(1u, true);
    in.host_alive = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.cause == OAMR_STOP_HOST_HEARTBEAT);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static void test_a_request_while_enabled_is_ignored(void) {
    setup();
    enable_to_enabled();
    pass(1u, true);
    CHECK(m.state == OAMR_MOTION_ENABLED && m.enables_ignored == 1u && m.enables_accepted == 1u);
}

static void test_a_reported_drive_event_stops(void) {
    setup();
    enable_to_enabled();
    oamr_motion_report(&m, OAMR_STOP_DRIVE_FAULT);
    pass(1u, false);
    CHECK(m.cause == OAMR_STOP_DRIVE_FAULT);
    CHECK(sim.cw[sim.n_cw - 1u] == OAMR_CW_DISABLE_VOLTAGE);
}

static unsigned count_cw(uint16_t cw) {
    unsigned i;
    unsigned n = 0u;
    for (i = 0u; i < sim.n_cw && i < 64u; ++i) {
        if (sim.cw[i] == cw) {
            n++;
        }
    }
    return n;
}

/* Independent firmware audit, 19 Dec round-4 spot-check, finding "TX capacity": duplicate stop-controlword retries must not occupy the transmit FIFO. The class: every retry of a stop
 * controlword (the quick stop and the disable voltage, in a controlled stop, in an immediate stop and after an escalation) whose previous request is still queued. */
static void test_a_stop_controlword_that_is_still_queued_is_not_queued_again_by_its_retry(void) {
    unsigned i;
    setup();
    enable_to_enabled();
    sim.drive_follows = false; /* the drive never answers */
    sim.hold_tx = true;        /* the bus is stuck: nothing that is queued leaves the controller */
    in.wheels_stopped = false;
    in.host_alive = false; /* a controlled stop: the quick-stop controlword */
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_STOPPING && count_cw(OAMR_CW_QUICK_STOP) == 1u);
    for (i = 0u; i < 60u; ++i) {
        pass(20u, false); /* 1.2 s: over the retry period (100 ms) and over the ramp (400 ms) */
    }
    CHECK(m.state == OAMR_MOTION_DISABLING);
    CHECK(count_cw(OAMR_CW_QUICK_STOP) == 1u);      /* its retries were not queued again behind it */
    CHECK(count_cw(OAMR_CW_DISABLE_VOLTAGE) == 1u); /* the stronger command went in once, when the ramp had run out, and its retries were not queued again either */
    /* The bus works again: a request that has gone out and was not followed by the drive is sent again, at the retry period. */
    sim.hold_tx = false;
    for (i = 0u; i < 30u; ++i) {
        pass(20u, false);
    }
    CHECK(count_cw(OAMR_CW_DISABLE_VOLTAGE) >= 2u);
}

static void test_the_retry_of_an_immediate_stop_is_not_queued_while_the_first_request_is_queued(void) {
    unsigned i;
    setup();
    enable_to_enabled();
    sim.drive_follows = false;
    sim.hold_tx = true;
    in.y32 = OAMR_Y32_STATE_OPEN; /* an immediate stop: the disable voltage first */
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && count_cw(OAMR_CW_DISABLE_VOLTAGE) == 1u);
    for (i = 0u; i < 40u; ++i) {
        pass(25u, false);
    }
    CHECK(count_cw(OAMR_CW_DISABLE_VOLTAGE) == 1u);
}

/* Finding "H2 TX diagnostics": a transmission that the controller reported is recorded whether or not the drive can confirm it. */
static void test_the_transmission_of_a_stop_frame_is_recorded_when_the_confirmation_is_blocked(void) {
    setup();
    enable_to_enabled();
    sim.statusword = 0x0018u; /* the drive is in fault: its state is not the answer to any command of ours */
    in.drive_fault = true;
    pass(1u, false);
    CHECK(m.first_frame_us != 0u && m.confirm_block == OAMR_CONFIRM_INDEPENDENT_STATE);
    pass(3u, false); /* the poll of the controller reports the request transmitted */
    CHECK(m.stop_tx_us != 0u && m.stop_tx_us == sim.req_tx[sim.last_req]);
    CHECK(m.disable_tx_us == m.stop_tx_us);
    CHECK(m.confirm_us == 0u && m.disable_confirm_us == 0u && m.confirm_block == OAMR_CONFIRM_INDEPENDENT_STATE); /* known TX is not a confirmation */
}

static void test_the_transmission_of_a_superseded_stop_frame_is_still_recorded(void) {
    uint32_t quick_stop_request;
    setup();
    enable_to_enabled();
    sim.drive_follows = false;
    in.host_alive = false;
    pass(1u, false); /* the quick stop */
    quick_stop_request = sim.last_req;
    CHECK(m.state == OAMR_MOTION_STOPPING && quick_stop_request != 0u);
    in.y32 = OAMR_Y32_STATE_OPEN; /* an immediate cause: the disable voltage takes the place of the quick stop before the drive answers */
    pass(5u, false);
    CHECK(m.confirm_block == OAMR_CONFIRM_SUPERSEDED);
    CHECK(sim.req_tx[quick_stop_request] != 0u);
    CHECK(m.stop_tx_us == sim.req_tx[quick_stop_request]); /* the quick stop went out, and the controller said so */
    CHECK(m.confirm_us == 0u);
}

/* ---- round 5 closing check (independent firmware audit, 20 Dec): stop episodes and the pairs of the record ------------------------------------------------------------ */

static void pass_without_status(unsigned dt_ms, bool edge) {
    sim.now += (uint64_t)dt_ms * MS;
    {
        uint32_t id;
        for (id = 1u; id <= sim.next_req && id < 128u; ++id) {
            if (sim.req_tx[id] == 0u && !sim.req_lost[id] && !sim.hold_tx && id != sim.hold_id && sim.req_enq[id] < sim.now) {
                sim.req_tx[id] = sim.now;
            }
        }
    }
    in.now_us = sim.now;
    in.statusword = 0u;
    in.statusword_valid = false; /* no fresh statusword: what the command changed is not known */
    in.statusword_us = 0u;
    in.drive_session = sim.session;
    in.enable_edge = edge;
    oamr_motion_tick(&m, &in);
}

/* A milestone of the record pairs an enqueue with the transmission of THE SAME request, or says "unknown" (0): the transmission must be that of a request that was enqueued at or before the
 * enqueue of the milestone and reported at or after it, and no request that came later may be the one. */
static bool pair_is_one_request(uint64_t cw_us, uint64_t tx_us) {
    uint32_t id;
    if (tx_us == 0u) {
        return true;
    }
    if (cw_us == 0u || tx_us < cw_us) {
        return false;
    }
    for (id = 1u; id <= sim.next_req && id < 128u; ++id) {
        if (sim.req_tx[id] == tx_us && sim.req_enq[id] <= cw_us) {
            return true;
        }
    }
    return false;
}

static bool is_stop_cw(uint16_t cw) {
    return cw == OAMR_CW_QUICK_STOP || cw == OAMR_CW_DISABLE_VOLTAGE;
}

/* Two queued requests of the same stop controlword with no other controlword between them: the second is a duplicate. */
static bool queued_stop_duplicate(void) {
    uint32_t i;
    uint32_t j;
    for (i = 1u; i <= sim.next_req && i < 128u; ++i) {
        if (!is_stop_cw(sim.req_cw[i]) || sim.req_tx[i] != 0u || sim.req_lost[i]) {
            continue;
        }
        for (j = i + 1u; j <= sim.next_req && j < 128u && is_stop_cw(sim.req_cw[j]); ++j) {
            if (sim.req_cw[j] == sim.req_cw[i] && sim.req_tx[j] == 0u && !sim.req_lost[j]) {
                return true;
            }
        }
    }
    return false;
}

/* The enqueue and the transmission of a milestone are those of its own request. */
static bool milestone_is_its_request(uint32_t id, uint64_t cw_us, uint64_t tx_us) {
    if (id == 0u || id >= 128u) {
        return true;
    }
    return cw_us == sim.req_enq[id] && (tx_us == 0u || tx_us == sim.req_tx[id]);
}

/* Once the stop controlword of the episode is accepted, the last controlword that the controller took is a stop controlword: nothing that drains after it can start the drive again. */
static bool last_command_is_a_stop(void) {
    const bool stop_accepted = (m.state == OAMR_MOTION_DISABLING && !m.disable_pending) || (m.state == OAMR_MOTION_STOPPING && !m.qs_pending);
    return !stop_accepted || is_stop_cw(sim.req_cw[sim.next_req]);
}

/* The stop of the last episode is still queued (the bus is stuck) and the drive shows switch on disabled: a fresh enable, Y32 opens again. */
static uint32_t old_disable_queued_then_enabling(bool shutdown_accepted) {
    uint32_t first_request;
    setup();
    enable_to_enabled();
    sim.drive_follows = false;
    sim.hold_tx = true; /* nothing queued leaves the controller */
    in.y32 = OAMR_Y32_STATE_OPEN;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && count_cw(OAMR_CW_DISABLE_VOLTAGE) == 1u);
    first_request = sim.last_req;
    sim.statusword = 0x0050u; /* the drive shows switch on disabled although the frame is still queued */
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED);
    in.y32 = OAMR_Y32_STATE_CLOSED;
    sim.accept_cw = shutdown_accepted; /* a full FIFO refuses the shutdown */
    pass(40u, true); /* a fresh enable */
    sim.accept_cw = true;
    CHECK(m.state == OAMR_MOTION_ENABLING);
    CHECK(count_cw(OAMR_CW_SHUTDOWN) == (shutdown_accepted ? 2u : 1u));
    in.y32 = OAMR_Y32_STATE_OPEN; /* the new episode */
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING);
    return first_request;
}

/* Finding B3, across episodes: the stop controlword of an earlier episode is still queued and nothing was queued after it; the new episode needs the same controlword: it is that frame, not
 * another one behind it, and the record keeps the enqueue of that frame (finding F2, 22 Dec follow-up check). */
static void test_a_new_episode_does_not_queue_a_stop_controlword_that_is_still_queued_from_the_last_one(void) {
    const uint32_t first_request = old_disable_queued_then_enabling(false);
    CHECK(count_cw(OAMR_CW_DISABLE_VOLTAGE) == 1u); /* no second copy behind the first */
    CHECK(!queued_stop_duplicate());
    CHECK(m.disable_request == first_request); /* the disable that goes out is the queued one */
    CHECK(m.disable_milestone_request == first_request && m.first_request == first_request);
    CHECK(m.disable_cw_us == sim.req_enq[first_request] && m.stop_cw_us == sim.req_enq[first_request]);
    CHECK(m.first_frame_us == sim.req_enq[first_request]);
    CHECK(m.disable_cw_us < m.stop_us); /* enqueued in the last episode, before this decision */
}

/* The 22 Dec follow-up check, "room in the FIFO": the shutdown of the fresh enable was queued behind the old disable. The old disable cannot stand in for the new one: a new disable is queued
 * behind the shutdown, and it is the last command. */
static void test_a_stop_controlword_queued_before_a_later_command_is_not_the_new_episodes_stop(void) {
    const uint32_t first_request = old_disable_queued_then_enabling(true);
    CHECK(count_cw(OAMR_CW_DISABLE_VOLTAGE) == 2u);
    CHECK(m.disable_request != first_request && m.disable_request == sim.last_req);
    CHECK(sim.req_cw[sim.next_req] == OAMR_CW_DISABLE_VOLTAGE && sim.req_cw[sim.next_req - 1u] == OAMR_CW_SHUTDOWN);
    CHECK(last_command_is_a_stop());
    CHECK(milestone_is_its_request(m.disable_milestone_request, m.disable_cw_us, m.disable_tx_us));
    CHECK(m.disable_cw_us >= m.stop_us);
}

/* Finding F2 (20 Dec): the disable milestone pairs the enqueue and the transmission of the SAME request after a retry. The audit's case: the disable was accepted without a valid prior status
 * (block NO_PRIOR_STATE), its transmission was seen when the retry was due, the retry was accepted, and the retry's transmission replaced the first one's. */
static void test_the_disable_milestone_after_a_retry_is_the_enqueue_and_the_transmission_of_one_request(void) {
    uint64_t enqueue_first;
    uint64_t tx_first;
    setup();
    enable_to_enabled();
    sim.drive_follows = false;
    sim.hold_tx = true;
    in.y32 = OAMR_Y32_STATE_OPEN;
    pass_without_status(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.confirm_block == OAMR_CONFIRM_NO_PRIOR_STATE);
    enqueue_first = m.disable_cw_us;
    CHECK(enqueue_first != 0u);
    sim.hold_tx = false;
    pass_without_status(120u, false); /* the poll reports the first request transmitted; the retry is due and is accepted */
    tx_first = m.stop_tx_us;
    CHECK(count_cw(OAMR_CW_DISABLE_VOLTAGE) == 2u);
    CHECK(tx_first != 0u);
    pass_without_status(2u, false); /* the retry is reported transmitted, later */
    CHECK(m.disable_cw_us == enqueue_first); /* the blocked evidence keeps the first request */
    CHECK(pair_is_one_request(m.disable_cw_us, m.disable_tx_us));
    CHECK(m.disable_tx_us == 0u || m.disable_tx_us == tx_first); /* the first request's transmission, or unknown: never the retry's */
    CHECK(pair_is_one_request(m.stop_cw_us, m.stop_tx_us));
}

static uint32_t pr_state = 4242u;

static uint32_t pr(uint32_t n) {
    pr_state = pr_state * 1664525u + 1013904223u;
    return (pr_state >> 8) % n;
}

/* Every milestone pair of the record (the first stop controlword and the disable voltage, enqueue and transmission) is one request or unknown, and at most one request of each stop
 * controlword is queued, over random episodes, retries, blocked and superseded evidence, a bus that is stuck and one that works. */
static void test_random_episodes_keep_every_milestone_pair_one_request_and_one_queued_request_per_controlword(void) {
    unsigned run;
    unsigned step;
    unsigned episodes = 0u;
    unsigned blocked = 0u;
    for (run = 0u; run < 300u; ++run) {
        setup();
        enable_to_enabled();
        for (step = 0u; step < 90u; ++step) {
            const bool nostatus = (pr(4u) == 0u);
            if (pr(30u) == 0u) {
                sim.hold_tx = !sim.hold_tx;
            }
            if (pr(40u) == 0u) {
                sim.drive_follows = !sim.drive_follows;
            }
            if (pr(25u) == 0u) {
                in.y32 = (in.y32 == OAMR_Y32_STATE_CLOSED) ? OAMR_Y32_STATE_OPEN : OAMR_Y32_STATE_CLOSED;
            }
            if (pr(35u) == 0u) {
                in.host_alive = !in.host_alive;
            }
            if (pr(50u) == 0u) {
                sim.statusword = 0x0050u;
            }
            if (pr(60u) == 0u && sim.next_req < 100u) {
                sim.req_lost[sim.last_req] = true;
            }
            if (nostatus) {
                pass_without_status(1u + pr(130u), m.state == OAMR_MOTION_DISABLED && pr(3u) == 0u);
            } else {
                pass(1u + pr(130u), m.state == OAMR_MOTION_DISABLED && pr(3u) == 0u);
            }
            if (sim.next_req >= 120u) {
                break;
            }
            CHECK(pair_is_one_request(m.stop_cw_us, m.stop_tx_us));
            CHECK(pair_is_one_request(m.disable_cw_us, m.disable_tx_us));
            CHECK(milestone_is_its_request(m.first_request, m.stop_cw_us, m.stop_tx_us));
            CHECK(milestone_is_its_request(m.disable_milestone_request, m.disable_cw_us, m.disable_tx_us));
            CHECK(!queued_stop_duplicate());
            CHECK(last_command_is_a_stop());
            if (m.confirm_block != OAMR_CONFIRM_NONE) {
                blocked++;
            }
        }
        episodes += m.stop_episode;
    }
    CHECK(episodes > 300u);
    CHECK(blocked > 300u);
}

int main(void) {
    RUN(test_the_cia402_patterns);
    RUN(test_boot_is_disabled_and_sends_nothing);
    RUN(test_the_full_enable_path_is_the_cia402_sequence);
    RUN(test_the_enable_waits_for_the_drive_and_times_out);
    RUN(test_an_enable_request_with_a_missing_condition_is_refused_and_consumed);
    RUN(test_a_drive_that_is_not_in_switch_on_disabled_refuses);
    RUN(test_every_stop_cause_has_its_response_and_nothing_re_enables);
    RUN(test_the_stop_type_table_is_the_owners);
    RUN(test_the_confirmation_by_the_drive_is_a_time_of_its_own);
    RUN(test_a_drive_that_restarts_after_the_stop_does_not_confirm_it);
    RUN(test_a_new_drive_session_between_the_request_and_the_statusword_does_not_confirm);
    RUN(test_a_statusword_received_before_the_transmission_does_not_confirm);
    RUN(test_a_stop_frame_that_was_never_transmitted_does_not_confirm_and_its_retry_does);
    RUN(test_the_retry_of_a_lost_stop_frame_is_followed_and_confirms);
    RUN(test_a_later_request_of_the_same_command_does_not_stand_in_for_the_one_that_is_followed);
    RUN(test_a_wrong_state_does_not_confirm);
    RUN(test_the_matching_response_confirms_and_the_two_milestones_of_a_controlled_stop_are_apart);
    RUN(test_a_fault_that_caused_the_stop_is_not_a_confirmation);
    RUN(test_a_supervisor_without_transmission_evidence_never_confirms);
    RUN(test_a_quick_stop_that_the_drive_ends_by_itself_leaves_the_supervisor_disabled);
    RUN(test_a_quick_stop_that_the_drive_does_not_follow_is_repeated_then_disabled);
    RUN(test_a_quick_stop_frame_that_the_controller_refused_is_sent_again);
    RUN(test_an_immediate_cause_during_a_quick_stop_changes_the_type);
    RUN(test_a_quick_stop_cause_while_enabling_is_a_disable_voltage);
    RUN(test_a_battery_or_permit_inhibit_refuses_the_enable_and_nothing_restarts);
    RUN(test_a_permit_denied_while_enabled_is_a_quick_stop);
    RUN(test_an_enable_with_a_latched_fault_is_refused_and_does_not_reset_it);
    RUN(test_a_fault_reset_clears_the_fault_and_a_fresh_enable_works);
    RUN(test_a_held_fault_reset_counter_does_nothing);
    RUN(test_a_fault_reset_that_the_drive_does_not_follow_leaves_the_fault_latched);
    RUN(test_a_fault_reset_in_the_wrong_place_is_refused_or_ignored);
    RUN(test_a_drive_that_faults_while_disabled_is_latched);
    RUN(test_a_fault_reset_with_an_active_emcy_is_refused_and_consumed);
    RUN(test_a_fault_reset_with_an_active_emcy_does_not_clear_the_latch_of_a_recovered_drive);
    RUN(test_a_running_fault_reset_does_not_finish_as_a_success_while_the_emcy_persists);
    RUN(test_a_fault_without_an_emcy_is_reset_by_0x0080);
    RUN(test_a_fault_code_that_persists_after_the_reset_keeps_the_latch);
    RUN(test_an_enable_with_an_active_emcy_is_refused_with_its_reason);
    RUN(test_a_statusword_fault_stops_at_once_and_a_cleared_fault_does_not_enable);
    RUN(test_the_drive_leaving_operation_enabled_stops_the_supervisor);
    RUN(test_the_ramp_has_a_time_limit);
    RUN(test_an_immediate_cause_during_the_ramp_wins);
    RUN(test_an_unconfirmed_disable_is_repeated_and_blocks_a_new_enable);
    RUN(test_a_controller_that_is_busy_delays_the_first_frame_and_nothing_else);
    RUN(test_a_controlword_that_the_drive_aborts_stops_the_enable);
    RUN(test_a_condition_lost_while_enabling_stops_without_a_ramp);
    RUN(test_a_request_while_enabled_is_ignored);
    RUN(test_a_reported_drive_event_stops);
    RUN(test_a_stop_controlword_that_is_still_queued_is_not_queued_again_by_its_retry);
    RUN(test_the_retry_of_an_immediate_stop_is_not_queued_while_the_first_request_is_queued);
    RUN(test_the_transmission_of_a_stop_frame_is_recorded_when_the_confirmation_is_blocked);
    RUN(test_the_transmission_of_a_superseded_stop_frame_is_still_recorded);
    RUN(test_a_new_episode_does_not_queue_a_stop_controlword_that_is_still_queued_from_the_last_one);
    RUN(test_a_stop_controlword_queued_before_a_later_command_is_not_the_new_episodes_stop);
    RUN(test_the_disable_milestone_after_a_retry_is_the_enqueue_and_the_transmission_of_one_request);
    RUN(test_random_episodes_keep_every_milestone_pair_one_request_and_one_queued_request_per_controlword);
    return TEST_END();
}

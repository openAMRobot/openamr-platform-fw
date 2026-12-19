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
    sim.zero_targets++;
    return true;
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
    const oamr_motion_ops_t ops = {sim_cw, sim_zero, NULL};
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
    sim.now += (uint64_t)dt_ms * MS;
    in.now_us = sim.now;
    in.statusword = sim.statusword;
    in.statusword_valid = true;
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
    setup();
    enable_to_enabled();
    sim.drive_follows = false; /* the drive does not react at once: it keeps showing operation enabled */
    in.cmd_fresh = false;
    in.wheels_stopped = false;
    pass(1u, false);
    t_cause = m.first_frame_us; /* the REQUEST of the first frame (the enqueue) */
    CHECK(t_cause != 0u && m.confirm_us == 0u); /* no confirmation yet: the statusword still shows operation enabled */
    pass(30u, false);
    CHECK(m.confirm_us == 0u);
    sim.statusword = 0x0017u; /* the drive reaches quick stop active 40 ms later */
    pass(10u, false);
    CHECK(m.confirm_us == sim.now && m.confirm_us >= t_cause + 40u * MS); /* the confirmation is its own time, later than the request */
    CHECK(m.first_frame_us == t_cause);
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
    CHECK(m.confirm_us == 0u || m.confirm_us > t_cause);
}

static void test_a_drive_that_restarts_after_the_stop_confirms_it_with_not_ready_to_switch_on(void) {
    setup();
    enable_to_enabled();
    in.readback_match = false; /* a read-back mismatch: an immediate stop, and the drive restarts */
    in.wheels_stopped = false;
    sim.drive_follows = false;
    pass(1u, false);
    CHECK(m.state == OAMR_MOTION_DISABLING && m.first_frame_us != 0u && m.confirm_us == 0u);
    sim.statusword = 0x0000u; /* the drive shows "not ready to switch on" */
    pass(5u, false);
    CHECK(m.state == OAMR_MOTION_DISABLED && m.confirm_us == sim.now); /* a confirmation, however the drive got there */
    in.readback_match = true;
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
    RUN(test_a_drive_that_restarts_after_the_stop_confirms_it_with_not_ready_to_switch_on);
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
    return TEST_END();
}

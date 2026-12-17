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
            sim.statusword = 0x0050u;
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
    if (immediate) {
        /* The first frame of the stop sequence is the disable controlword, sent in the pass that sees the cause, and the zero targets follow. */
        CHECK(sim.n_cw == cw_before + 1u && sim.cw[cw_before] == OAMR_CW_DISABLE_VOLTAGE);
        CHECK(sim.cw_us[cw_before] == t_cause);
        CHECK(m.first_frame_us == t_cause);
        CHECK(sim.zero_targets >= 1u);
        CHECK(!oamr_motion_permit(&m));
    } else {
        CHECK(m.state == OAMR_MOTION_STOPPING);
        CHECK(oamr_motion_permit(&m) && oamr_motion_force_zero_command(&m)); /* the ramp: the command is zero, targets go down at the limit */
        CHECK(sim.n_cw == cw_before);
        in.wheels_stopped = true;
        pass(10u, false);
        CHECK(sim.n_cw == cw_before + 1u && sim.cw[cw_before] == OAMR_CW_DISABLE_VOLTAGE);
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

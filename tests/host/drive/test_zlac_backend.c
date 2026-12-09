/* SPDX-License-Identifier: MIT */
/*
 * ZLAC backend and drive control against an in-test drive model that answers
 * SDO uploads from an object dictionary and injects heartbeat, TPDO, EMCY.
 * Every frame the backend sends is captured; the bus-trace checks prove the
 * backend never sends 6040h, NMT, an SDO download, or a non-zero target while
 * disabled.
 */
#include "test_harness.h"

#include "oamr/drive_control.h"
#include "oamr/zd_pwm_encoder_backend.h"
#include "oamr/zlac_backend.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define NODE 1u
#define MAX_TRACE 20000u

typedef struct {
    uint16_t index;
    uint8_t sub;
    uint8_t size;
    uint32_t value;
} od_entry_t;

static od_entry_t od[48];
static unsigned n_od;
static oamr_co_frame_t trace[MAX_TRACE];
static unsigned n_trace;
static oamr_co_frame_t pending_answer;
static bool have_answer;
static bool drive_silent; /* no SDO answers */
static bool tx_fail;

static void od_set(uint16_t index, uint8_t sub, uint8_t size, uint32_t value)
{
    unsigned i;
    for (i = 0; i < n_od; ++i) {
        if (od[i].index == index && od[i].sub == sub) {
            od[i].size = size;
            od[i].value = value;
            return;
        }
    }
    od[n_od].index = index;
    od[n_od].sub = sub;
    od[n_od].size = size;
    od[n_od].value = value;
    n_od++;
}

/* Factory drive plus commissioning to the pinned table: every COMPARE entry
 * at its expected value, every PENDING object present. */
static void od_commissioned(void)
{
    uint8_t n = 0;
    const oamr_zlac_pin_t *t = oamr_zlac_pinned_table(&n);
    uint8_t i;
    n_od = 0;
    for (i = 0; i < n; ++i) {
        if (t[i].kind == OAMR_ZLAC_PIN_COMPARE) {
            od_set(t[i].index, t[i].subindex, t[i].size, t[i].expected);
        } else {
            od_set(t[i].index, t[i].subindex, 2u, 0u);
        }
    }
}

static bool capture_send(void *ctx, const oamr_co_frame_t *f)
{
    unsigned i;
    (void)ctx;
    if (tx_fail) {
        return false;
    }
    if (n_trace < MAX_TRACE) {
        trace[n_trace++] = *f;
    }
    if (f->id == 0x600u + NODE && !drive_silent) {
        uint16_t index = (uint16_t)(f->data[1] | (f->data[2] << 8));
        uint8_t sub = f->data[3];
        (void)memset(&pending_answer, 0, sizeof(pending_answer));
        pending_answer.id = 0x580u + NODE;
        pending_answer.dlc = 8u;
        pending_answer.data[1] = f->data[1];
        pending_answer.data[2] = f->data[2];
        pending_answer.data[3] = sub;
        pending_answer.data[0] = 0x80u; /* abort unless found */
        pending_answer.data[4] = 0x00u;
        pending_answer.data[5] = 0x00u;
        pending_answer.data[6] = 0x02u;
        pending_answer.data[7] = 0x06u; /* 0602 0000: object does not exist */
        for (i = 0; i < n_od; ++i) {
            if (od[i].index == index && od[i].sub == sub) {
                uint8_t n = (uint8_t)(4u - od[i].size);
                pending_answer.data[0] = (uint8_t)(0x43u | (n << 2));
                pending_answer.data[4] = (uint8_t)(od[i].value & 0xFFu);
                pending_answer.data[5] = (uint8_t)((od[i].value >> 8) & 0xFFu);
                pending_answer.data[6] = (uint8_t)((od[i].value >> 16) & 0xFFu);
                pending_answer.data[7] = (uint8_t)((od[i].value >> 24) & 0xFFu);
                break;
            }
        }
        have_answer = true;
    }
    return true;
}

static oamr_zlac_config_t zcfg(void)
{
    oamr_zlac_config_t c;
    (void)memset(&c, 0, sizeof(c));
    c.node_id = NODE;
    c.left_sign = 1;
    c.right_sign = -1; /* test value: mirrored right motor */
    c.units.target_divisor = 1u;
    c.units.feedback_divisor = 10u;
    c.units.max_target_rpm = 1000.0f;
    c.sdo_timeout_us = 50000u;
    c.sdo_retries = 0u;
    c.readback_max_age_us = 5000000u;
    c.heartbeat_timeout_us = 300000u;
    c.feedback_max_age_us = 60000u;
    c.max_feedback_rpm = 1100.0f;
    c.send = capture_send;
    c.send_ctx = NULL;
    return c;
}

static oamr_drive_control_config_t ccfg(void)
{
    oamr_drive_control_config_t c;
    (void)memset(&c, 0, sizeof(c));
    c.configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN;
    c.geometry.wheel_radius_m = 0.098f;
    c.geometry.track_m = 0.400f;
    c.limits.max_linear_mps = 0.5f;
    c.limits.max_angular_rps = 1.0f;
    c.limits.max_wheel_rim_mps = 0.5f;
    c.limits.linear_accel_mps2 = 0.5f;
    c.limits.linear_decel_mps2 = 1.5f;
    c.limits.angular_accel_rps2 = 2.0f;
    c.limits.angular_decel_rps2 = 3.0f;
    c.odometry.geometry = c.geometry;
    c.odometry.counts_per_rev = 4096.0f;
    c.odometry.max_delta_counts = 20000u;
    return c;
}

/* Test double for lane H: grants when the view is healthy. Not a provider. */
static uint32_t permit_calls;
static uint32_t fault_calls[16];
static uint32_t request_calls;
static oamr_drive_state_request_t last_request;
static oamr_drive_safety_view_t last_view;

static oamr_drive_permit_t t_permit(void *ctx, const oamr_drive_safety_view_t *v)
{
    (void)ctx;
    permit_calls++;
    last_view = *v;
    if (!v->readback_all_match || !v->heartbeat_alive || v->bus_off ||
        (v->statusword & 0x0008u) != 0u || !v->left_feedback_valid || !v->right_feedback_valid) {
        return OAMR_DRIVE_PERMIT_DENIED;
    }
    return OAMR_DRIVE_PERMIT_GRANTED;
}

static bool t_fresh(void *ctx, uint64_t c, uint64_t n)
{
    (void)ctx;
    return c != 0u && n >= c && n - c <= 100000u;
}

static void t_fault(void *ctx, const oamr_drive_fault_report_t *r)
{
    (void)ctx;
    if ((unsigned)r->kind < 16u) {
        fault_calls[r->kind]++;
    }
}

static void t_request(void *ctx, oamr_drive_state_request_t r)
{
    (void)ctx;
    request_calls++;
    last_request = r;
}

static oamr_drive_safety_hooks_t test_hooks = {NULL, t_permit, t_fresh, t_fault, t_request};

static oamr_zlac_backend_t zb;
static oamr_drive_control_t ctl;
static uint64_t now;
static int32_t pos[2];
static int32_t vel_raw[2];
static uint16_t statusword;
static bool drive_alive;
static bool drive_tpdo;

static void reset_world(void)
{
    n_trace = 0;
    have_answer = false;
    drive_silent = false;
    tx_fail = false;
    permit_calls = 0;
    request_calls = 0;
    (void)memset(fault_calls, 0, sizeof(fault_calls));
    now = 1000u;
    pos[0] = pos[1] = 0;
    vel_raw[0] = vel_raw[1] = 0;
    statusword = 0x0637u; /* operation enabled */
    drive_alive = true;
    drive_tpdo = true;
    od_commissioned();
}

static void start(const oamr_drive_safety_hooks_t *hooks)
{
    oamr_zlac_config_t z = zcfg();
    oamr_drive_control_config_t c = ccfg();
    oamr_drive_backend_t be = {&oamr_zlac_backend_ops, &zb};
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &c, be, &z, hooks,
                                  now) == OAMR_STATUS_OK);
}

static void put32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
    p[2] = (uint8_t)(u >> 16);
    p[3] = (uint8_t)(u >> 24);
}

static void deliver(const oamr_co_frame_t *f)
{
    (void)oamr_zlac_backend_on_frame(&zb, f, now);
}

static void drive_emits(unsigned tick)
{
    oamr_co_frame_t f;
    if (have_answer) {
        have_answer = false;
        deliver(&pending_answer);
    }
    if (drive_alive && tick % 5u == 0u) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x700u + NODE;
        f.dlc = 1u;
        f.data[0] = drive_tpdo ? 0x05u : 0x7Fu;
        deliver(&f);
    }
    if (drive_alive && drive_tpdo) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x180u + NODE;
        f.dlc = 8u;
        put32(&f.data[0], pos[0]);
        put32(&f.data[4], pos[1]);
        deliver(&f);
        f.id = 0x280u + NODE;
        put32(&f.data[0], vel_raw[0]);
        put32(&f.data[4], vel_raw[1]);
        deliver(&f);
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x380u + NODE;
        f.dlc = 2u;
        f.data[0] = (uint8_t)statusword;
        f.data[1] = (uint8_t)(statusword >> 8);
        deliver(&f);
    }
}

static void run_ticks(unsigned n, bool command, float v, float w)
{
    unsigned i;
    oamr_twist_t t;
    t.linear_mps = v;
    t.angular_rps = w;
    for (i = 0; i < n; ++i) {
        now += 20000u;
        drive_emits(i);
        if (command) {
            (void)oamr_drive_control_set_command(&ctl, &t, now);
        }
        CHECK(oamr_drive_control_tick(&ctl, now) == OAMR_STATUS_OK);
    }
}

static int32_t get32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                     ((uint32_t)p[3] << 24));
}

/* Bus-trace rule: only 600h+node upload requests (40h) and 300h+node RPDO1. */
static bool trace_is_read_only_plus_rpdo(unsigned from, bool allow_nonzero)
{
    unsigned i;
    for (i = from; i < n_trace; ++i) {
        const oamr_co_frame_t *f = &trace[i];
        if (f->id == 0x600u + NODE) {
            if (f->dlc != 8u || f->data[0] != 0x40u) {
                return false;
            }
            /* never asks for anything but the pinned table */
        } else if (f->id == 0x300u + NODE) {
            if (f->dlc != 8u) {
                return false;
            }
            if (!allow_nonzero && (get32(&f->data[0]) != 0 || get32(&f->data[4]) != 0)) {
                return false;
            }
        } else {
            return false; /* NMT 000h, SYNC, 200h (controlword RPDO0), anything else */
        }
    }
    return true;
}

static unsigned count_nonzero_rpdo(unsigned from)
{
    unsigned i;
    unsigned n = 0;
    for (i = from; i < n_trace; ++i) {
        if (trace[i].id == 0x300u + NODE &&
            (get32(&trace[i].data[0]) != 0 || get32(&trace[i].data[4]) != 0)) {
            n++;
        }
    }
    return n;
}

static void pr1_no_provider_full_drive_never_moves(void)
{
    const oamr_drive_status_t *st;
    reset_world();
    start(NULL);
    run_ticks(500, true, 0.4f, 0.3f);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->backend.readback == OAMR_DRIVE_READBACK_PENDING); /* rulings open */
    CHECK(st->backend.heartbeat_alive);
    CHECK(st->backend.left.valid && st->backend.right.valid);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_NO_PROVIDER) != 0u);
    CHECK(count_nonzero_rpdo(0) == 0u);
    CHECK(trace_is_read_only_plus_rpdo(0, false));
    CHECK(zb.rpdo_sent == 500u);
    CHECK(zb.sdo_requests_sent > 50u);
}

static void pending_rulings_keep_readback_pending(void)
{
    const oamr_drive_status_t *st;
    reset_world();
    start(&test_hooks);
    run_ticks(200, true, 0.3f, 0.0f);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->backend.readback == OAMR_DRIVE_READBACK_PENDING);
    CHECK(st->backend.readback_first_index == 0x2000u); /* first PENDING entry */
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_READBACK) != 0u);
    CHECK(!last_view.readback_all_match);
    CHECK(count_nonzero_rpdo(0) == 0u);
    CHECK(fault_calls[OAMR_DRIVE_FAULT_READBACK] == 1u);
    CHECK(zb.pin_reports[17].result == OAMR_ZLAC_PIN_RESULT_PENDING);
    CHECK(zb.pin_reports[17].read_valid);
}

static void mismatch_found_and_named(void)
{
    const oamr_drive_status_t *st;
    reset_world();
    od_set(0x1601u, 0x02u, 4u, 0u); /* factory: RPDO1 second entry unmapped */
    start(&test_hooks);
    run_ticks(200, true, 0.3f, 0.0f);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->backend.readback == OAMR_DRIVE_READBACK_MISMATCH);
    CHECK(st->backend.readback_first_index == 0x1601u);
    CHECK(st->backend.readback_first_subindex == 0x02u);
    CHECK(st->backend.readback_first_result == (uint8_t)OAMR_ZLAC_PIN_RESULT_MISMATCH);
    CHECK(count_nonzero_rpdo(0) == 0u);
    /* Wrong size is caught too. */
    reset_world();
    od_set(0x6060u, 0x00u, 2u, 3u);
    start(&test_hooks);
    run_ticks(200, false, 0.0f, 0.0f);
    CHECK(oamr_drive_control_status(&ctl)->backend.readback_first_result ==
          (uint8_t)OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH);
}

static void silent_drive_is_unverified(void)
{
    const oamr_drive_status_t *st;
    reset_world();
    drive_silent = true;
    start(&test_hooks);
    run_ticks(400, true, 0.3f, 0.0f);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->backend.readback == OAMR_DRIVE_READBACK_UNVERIFIED);
    CHECK(count_nonzero_rpdo(0) == 0u);
    CHECK(trace_is_read_only_plus_rpdo(0, false));
}

static void bring_to_motion(void)
{
    reset_world();
    start(&test_hooks);
}

/* Simulates the owner's rulings: every PENDING entry becomes a COMPARE
 * entry (re-pointed at 1018h:01 so the model drive can answer it). The real
 * ruling is a one-line change per entry in zlac_pinned_table.c. */
static oamr_zlac_pin_t ruled_table[OAMR_ZLAC_PINNED_MAX];

static void make_all_compare(void)
{
    uint8_t i;
    for (i = 0; i < zb.n_pins; ++i) {
        ruled_table[i] = zb.pins[i];
        if (ruled_table[i].kind == OAMR_ZLAC_PIN_PENDING) {
            ruled_table[i].kind = OAMR_ZLAC_PIN_COMPARE;
            ruled_table[i].index = 0x1018u;
            ruled_table[i].subindex = 0x01u;
            ruled_table[i].size = 4u;
            ruled_table[i].mask = 0xFFFFFFFFu;
            ruled_table[i].expected = 0x100u;
            zb.objects[i].index = 0x1018u;
            zb.objects[i].subindex = 0x01u;
        }
    }
    zb.pins = ruled_table;
}

static void healthy_granted_moves_with_signs_and_units(void)
{
    const oamr_drive_status_t *st;
    unsigned mark;
    bring_to_motion();
    make_all_compare();
    run_ticks(200, false, 0.0f, 0.0f); /* read-back completes */
    st = oamr_drive_control_status(&ctl);
    CHECK(st->backend.readback == OAMR_DRIVE_READBACK_MATCH);
    CHECK(st->inhibit == OAMR_DRIVE_INHIBIT_COMMAND);
    mark = n_trace;
    run_ticks(100, true, 0.3f, 0.0f);
    CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    CHECK(request_calls >= 1u && last_request == OAMR_DRIVE_REQ_OPERATION_ENABLED);
    /* 0.3 m/s / 0.098 m = 3.061 rad/s = 29.2 r/min -> 29; right mirrored. */
    CHECK(zb.last_target_raw[0] == 29);
    CHECK(zb.last_target_raw[1] == -29);
    CHECK(count_nonzero_rpdo(mark) > 0u);
    CHECK(trace_is_read_only_plus_rpdo(0, true));
}

static void feedback_signs_and_odometry(void)
{
    const oamr_drive_status_t *st;
    unsigned i;
    bring_to_motion();
    make_all_compare();
    vel_raw[0] = 292;  /* 29.2 r/min forward on the left */
    vel_raw[1] = -292; /* mirrored right */
    for (i = 0; i < 50; ++i) {
        pos[0] += 100;
        pos[1] -= 100;
        run_ticks(1, false, 0.0f, 0.0f);
    }
    st = oamr_drive_control_status(&ctl);
    CHECK(st->measured_valid);
    CHECK(fabsf(st->measured.linear_mps - 29.2f * 0.10471976f * 0.098f) < 1e-3f);
    CHECK(fabsf(st->measured.angular_rps) < 1e-4f);
    CHECK(st->pose.x_m > 0.0);
    CHECK(fabs(st->pose.yaw_rad) < 1e-9);
}

static void heartbeat_loss_reported_and_disables(void)
{
    const oamr_drive_status_t *st;
    unsigned mark;
    bring_to_motion();
    make_all_compare();
    run_ticks(200, true, 0.3f, 0.0f);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    drive_alive = false;
    run_ticks(4, false, 0.0f, 0.0f); /* position expires before heartbeat */
    CHECK(!st->odometry_valid);
    run_ticks(30, true, 0.3f, 0.0f); /* 600 ms > 300 ms */
    CHECK(fault_calls[OAMR_DRIVE_FAULT_HEARTBEAT_LOST] == 1u);
    CHECK(fault_calls[OAMR_DRIVE_FAULT_FEEDBACK_LOST] == 1u);
    CHECK(!st->backend.heartbeat_alive);
    mark = n_trace;
    run_ticks(10, true, 0.3f, 0.0f);
    CHECK(count_nonzero_rpdo(mark) == 0u);
    CHECK(last_request == OAMR_DRIVE_REQ_DISABLED);
}

static void drive_restart_rereads_and_rebases(void)
{
    oamr_co_frame_t boot;
    uint32_t restarts;
    double x;
    bring_to_motion();
    make_all_compare();
    pos[0] = 5000;
    pos[1] = -5000;
    run_ticks(100, false, 0.0f, 0.0f);
    pos[0] += 200;
    pos[1] -= 200;
    run_ticks(1, false, 0.0f, 0.0f);
    x = oamr_drive_control_status(&ctl)->pose.x_m;
    CHECK(x > 0.0);
    restarts = zb.readback_restarts;
    (void)memset(&boot, 0, sizeof(boot));
    boot.id = 0x700u + NODE;
    boot.dlc = 1u;
    boot.data[0] = 0x00u;
    deliver(&boot);
    CHECK(zb.readback_restarts == restarts + 1u);
    drive_tpdo = false;
    run_ticks(1, false, 0.0f, 0.0f);
    CHECK(!oamr_drive_control_status(&ctl)->odometry_valid);
    drive_tpdo = true;
    pos[0] = 3; /* counters restart near zero */
    pos[1] = -3;
    run_ticks(1, false, 0.0f, 0.0f);
    CHECK(fault_calls[OAMR_DRIVE_FAULT_DRIVE_RESTART] == 1u);
    CHECK(oamr_drive_control_status(&ctl)->backend.readback == OAMR_DRIVE_READBACK_RUNNING);
    CHECK(oamr_drive_control_status(&ctl)->pose.x_m == x);
    CHECK(oamr_drive_control_status(&ctl)->state == OAMR_DRIVE_STATE_DISABLED);
}

static void bus_off_and_recovery(void)
{
    const oamr_drive_status_t *st;
    unsigned mark;
    uint32_t restarts;
    bring_to_motion();
    make_all_compare();
    run_ticks(200, true, 0.3f, 0.0f);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    oamr_zlac_backend_set_bus_off(&zb, true, now);
    mark = n_trace;
    run_ticks(5, true, 0.3f, 0.0f);
    CHECK(n_trace == mark); /* nothing sent while bus-off */
    CHECK(!st->odometry_valid);
    CHECK(st->backend.bus_off);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_BUS) != 0u);
    CHECK(fault_calls[OAMR_DRIVE_FAULT_BUS_OFF] == 1u);
    restarts = zb.readback_restarts;
    oamr_zlac_backend_set_bus_off(&zb, false, now);
    CHECK(zb.readback_restarts == restarts + 1u);
    run_ticks(1, true, 0.3f, 0.0f);
    CHECK(fault_calls[OAMR_DRIVE_FAULT_BUS_RECOVERED] == 1u);
    CHECK(st->state == OAMR_DRIVE_STATE_DISABLED); /* until read-back matches again */
    run_ticks(200, true, 0.3f, 0.0f);
    CHECK(st->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(count_nonzero_rpdo(mark) == 0u);
    CHECK(oamr_zlac_backend_reconfigure(&zb, now));
    run_ticks(200, true, 0.3f, 0.0f);
    CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
}

static void fault_statusword_and_emcy(void)
{
    const oamr_drive_status_t *st;
    oamr_co_frame_t e;
    unsigned mark;
    bring_to_motion();
    make_all_compare();
    run_ticks(200, true, 0.3f, 0.0f);
    st = oamr_drive_control_status(&ctl);
    statusword = 0x0638u; /* fault bit */
    mark = n_trace;
    run_ticks(3, true, 0.3f, 0.0f);
    CHECK(fault_calls[OAMR_DRIVE_FAULT_STATUSWORD] == 1u);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_FAULT) != 0u);
    CHECK(count_nonzero_rpdo(mark) == 0u);
    statusword = 0x0637u;
    run_ticks(3, true, 0.3f, 0.0f);
    CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    (void)memset(&e, 0, sizeof(e));
    e.id = 0x80u + NODE;
    e.dlc = 8u;
    e.data[0] = 0x10u;
    e.data[1] = 0x32u; /* 3210h */
    e.data[2] = 0x04u;
    deliver(&e);
    mark = n_trace;
    run_ticks(3, true, 0.3f, 0.0f);
    CHECK(fault_calls[OAMR_DRIVE_FAULT_EMCY] == 1u);
    CHECK(st->backend.emcy_active && st->backend.last_emcy_code == 0x3210u);
    CHECK(count_nonzero_rpdo(mark) == 0u);
    e.data[0] = 0u;
    e.data[1] = 0u;
    e.data[2] = 0u;
    deliver(&e);
    run_ticks(3, true, 0.3f, 0.0f);
    CHECK(!st->backend.emcy_active);
}

static void malformed_frames_rejected(void)
{
    oamr_co_frame_t f;
    uint32_t before;
    bring_to_motion();
    run_ticks(10, false, 0.0f, 0.0f);
    before = zb.rx_rejected;
    (void)memset(&f, 0, sizeof(f));
    f.id = 0x280u + NODE;
    f.dlc = 4u;
    CHECK(oamr_zlac_backend_on_frame(&zb, &f, now));
    f.id = 0x380u + NODE;
    f.dlc = 8u;
    CHECK(oamr_zlac_backend_on_frame(&zb, &f, now));
    f.dlc = 2u;
    CHECK(oamr_zlac_backend_on_frame(&zb, &f, now - 30000u)); /* out of order */
    CHECK(zb.rx_rejected == before + 3u);
    f.id = 0x181u + NODE; /* other node */
    CHECK(!oamr_zlac_backend_on_frame(&zb, &f, now));
    f.id = 0x180u + NODE;
    f.extended = true;
    CHECK(!oamr_zlac_backend_on_frame(&zb, &f, now));
}

static void implausible_feedback_invalid(void)
{
    bring_to_motion();
    vel_raw[0] = 20000; /* 2000 r/min > 1100 */
    run_ticks(5, false, 0.0f, 0.0f);
    CHECK(!oamr_drive_control_status(&ctl)->backend.left.valid);
    CHECK(oamr_drive_control_status(&ctl)->backend.right.valid);
    CHECK((oamr_drive_control_status(&ctl)->inhibit & OAMR_DRIVE_INHIBIT_FEEDBACK) != 0u);
}

static void bad_backend_config_rejected(void)
{
    oamr_zlac_config_t z = zcfg();
    oamr_drive_control_config_t c = ccfg();
    oamr_drive_backend_t be = {&oamr_zlac_backend_ops, &zb};
    reset_world();
    z.right_sign = 0;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &c, be, &z,
                                  &test_hooks, now) == OAMR_STATUS_OK);
    CHECK(oamr_drive_control_status(&ctl)->mismatch == OAMR_DRIVE_MISMATCH_BACKEND_CONFIG);
    run_ticks(20, true, 0.3f, 0.0f);
    CHECK(n_trace == 0u); /* an unconfigured backend sends nothing */
    z = zcfg();
    z.node_id = 0u;
    CHECK(oamr_zlac_backend_ops.init(&zb, &z, 0u) == OAMR_STATUS_INVALID);
    z = zcfg();
    z.units.target_divisor = 0u;
    CHECK(oamr_zlac_backend_ops.init(&zb, &z, 0u) == OAMR_STATUS_INVALID);
    z = zcfg();
    z.send = NULL;
    CHECK(oamr_zlac_backend_ops.init(&zb, &z, 0u) == OAMR_STATUS_INVALID);
}

static void tx_failure_counted(void)
{
    bring_to_motion();
    make_all_compare();
    run_ticks(200, true, 0.3f, 0.0f);
    CHECK(oamr_drive_control_status(&ctl)->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    tx_fail = true;
    run_ticks(5, true, 0.3f, 0.0f);
    const oamr_drive_status_t *st = oamr_drive_control_status(&ctl);
    CHECK(st->backend.tx_failures >= 5u);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_BUS) != 0u);
    CHECK(st->state == OAMR_DRIVE_STATE_DISABLED);
    tx_fail = false;
    unsigned mark = n_trace;
    run_ticks(4, false, 0.0f, 0.0f);
    CHECK(count_nonzero_rpdo(mark) == 0u);

}

static void transport_health_inhibits_and_requires_new_commands(void)
{
    bring_to_motion();
    make_all_compare();
    run_ticks(200, true, 0.3f, 0.0f);
    const oamr_drive_status_t *st = oamr_drive_control_status(&ctl);
    CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    for (unsigned fault = 0u; fault < 3u; ++fault) {
        oamr_zlac_backend_set_transport_health(&zb, fault == 0u, fault == 1u, fault == 2u);
        unsigned mark = n_trace;
        run_ticks(1, true, 0.3f, 0.0f);
        CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_BUS) != 0u);
        CHECK(st->backend.bus_start_failed == (fault == 0u));
        CHECK(st->backend.bus_error_passive == (fault == 1u));
        CHECK(st->backend.bus_tx_failed == (fault == 2u));
        CHECK(!st->backend.bus_off);
        oamr_zlac_backend_set_transport_health(&zb, false, false, false);
        run_ticks(1, false, 0.0f, 0.0f);
        CHECK(count_nonzero_rpdo(mark) == 0u);
        run_ticks(1, true, 0.3f, 0.0f);
        CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    }
}

/* ---- RC2-F07 fault validation: backend inhibits with a permit double that grants everything ----
 *
 * t_permit above denies for stale heartbeat, read-back, bus-off, drive fault and invalid
 * feedback by itself, so it hides the backend's own inhibit bits. The real permit provider
 * is not in this tree. These cases use a double that grants whatever it is shown, so only
 * the backend's inhibit bits stand between a fault and a non-zero target. The double is a
 * test fixture, not a permit provider and not safety evidence. */

static oamr_drive_permit_t t_permit_any(void *ctx, const oamr_drive_safety_view_t *v)
{
    (void)ctx;
    (void)v;
    return OAMR_DRIVE_PERMIT_GRANTED;
}

static oamr_drive_safety_hooks_t grant_all_hooks = {NULL, t_permit_any, t_fresh, t_fault, t_request};

typedef struct {
    bool heartbeat;
    bool position;
    bool velocity;
    bool statusword;
} parts_t;

static void emit_parts(unsigned tick, const parts_t *p)
{
    oamr_co_frame_t f;
    if (have_answer) {
        have_answer = false;
        deliver(&pending_answer);
    }
    if (p->heartbeat && tick % 5u == 0u) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x700u + NODE;
        f.dlc = 1u;
        f.data[0] = 0x05u;
        deliver(&f);
    }
    if (p->position) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x180u + NODE;
        f.dlc = 8u;
        put32(&f.data[0], pos[0]);
        put32(&f.data[4], pos[1]);
        deliver(&f);
    }
    if (p->velocity) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x280u + NODE;
        f.dlc = 8u;
        put32(&f.data[0], vel_raw[0]);
        put32(&f.data[4], vel_raw[1]);
        deliver(&f);
    }
    if (p->statusword) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x380u + NODE;
        f.dlc = 2u;
        f.data[0] = (uint8_t)statusword;
        f.data[1] = (uint8_t)(statusword >> 8);
        deliver(&f);
    }
}

static void run_parts(unsigned n, const parts_t *p, bool command)
{
    unsigned i;
    oamr_twist_t t = {0.3f, 0.0f};
    for (i = 0; i < n; ++i) {
        now += 20000u;
        emit_parts(i, p);
        if (command) {
            (void)oamr_drive_control_set_command(&ctl, &t, now);
        }
        CHECK(oamr_drive_control_tick(&ctl, now) == OAMR_STATUS_OK);
    }
}

/* Healthy, read-back MATCH, moving, with the grant-everything permit double. */
static void healthy_and_moving_with_grant_all(void)
{
    reset_world();
    start(&grant_all_hooks);
    make_all_compare();
    run_ticks(200, false, 0.0f, 0.0f); /* read-back completes */
    run_ticks(100, true, 0.3f, 0.0f);
    CHECK(oamr_drive_control_status(&ctl)->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
}

static void own_inhibit_bits_stop_motion_when_the_permit_double_grants_everything(void)
{
    static const struct {
        const char *name;
        parts_t parts;
        unsigned ticks;
        uint32_t bit;
    } cases[] = {
        {"heartbeat silent", {false, true, true, true}, 20u, OAMR_DRIVE_INHIBIT_HEARTBEAT},
        {"statusword silent", {true, true, true, false}, 5u, OAMR_DRIVE_INHIBIT_FAULT},
        {"wheel feedback silent", {true, false, false, true}, 5u, OAMR_DRIVE_INHIBIT_FEEDBACK},
    };
    unsigned i;

    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        const oamr_drive_status_t *st;
        unsigned mark;
        healthy_and_moving_with_grant_all();
        st = oamr_drive_control_status(&ctl);
        run_parts(cases[i].ticks, &cases[i].parts, true);
        CHECK((st->inhibit & cases[i].bit) == cases[i].bit);
        CHECK(st->state == OAMR_DRIVE_STATE_DISABLED);
        mark = n_trace;
        run_parts(5, &cases[i].parts, true);
        CHECK(count_nonzero_rpdo(mark) == 0u);
        if (count_nonzero_rpdo(mark) != 0u) {
            (void)fprintf(stderr, "case \"%s\" sent a non-zero target\n", cases[i].name);
        }
    }

    /* Drive stops answering SDO reads: the read-back pins go stale, state must not stay usable. */
    healthy_and_moving_with_grant_all();
    drive_silent = true;
    run_ticks(350, true, 0.3f, 0.0f); /* 7 s > 5 s read-back age */
    CHECK((oamr_drive_control_status(&ctl)->inhibit & OAMR_DRIVE_INHIBIT_READBACK) != 0u);
    {
        unsigned mark = n_trace;
        run_ticks(5, true, 0.3f, 0.0f);
        CHECK(count_nonzero_rpdo(mark) == 0u);
    }
}

static void each_wheel_with_implausible_feedback_is_inhibited(void)
{
    unsigned wheel;
    for (wheel = 0u; wheel < 2u; ++wheel) {
        const oamr_drive_status_t *st;
        unsigned mark;
        healthy_and_moving_with_grant_all();
        st = oamr_drive_control_status(&ctl);
        vel_raw[wheel] = wheel == 0u ? 20000 : -20000; /* 2000 r/min > 1100 */
        run_ticks(5, true, 0.3f, 0.0f);
        CHECK(wheel == 0u ? !st->backend.left.valid : !st->backend.right.valid);
        CHECK(wheel == 0u ? st->backend.right.valid : st->backend.left.valid);
        CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_FEEDBACK) != 0u);
        CHECK(st->state == OAMR_DRIVE_STATE_DISABLED);
        mark = n_trace;
        run_ticks(5, true, 0.3f, 0.0f);
        CHECK(count_nonzero_rpdo(mark) == 0u);
    }
}

/* The backend refuses a non-zero target on its own inhibit, independent of the control
 * layer above it, at the moment the target is handed over (no poll in between). Each case
 * freshens every source except the one under test. */
static void backend_refuses_a_non_zero_target_when_one_source_is_stale(void)
{
    static const struct {
        const char *name;
        parts_t fresh;
        uint64_t advance_us;
    } cases[] = {
        {"nothing fresh", {false, false, false, false}, 1000000u},
        {"statusword stale", {true, true, true, false}, 100000u},
        {"heartbeat stale", {false, true, true, true}, 400000u},
        {"read-back pins stale", {true, true, true, true}, 6000000u},
    };
    const oamr_wheel_speeds_t go = {2.0f, 2.0f};
    unsigned i;

    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        uint32_t blocked;
        healthy_and_moving_with_grant_all();
        /* Positive control: the same call passes while everything is fresh. */
        CHECK(oamr_zlac_backend_ops.set_wheel_velocities(&zb, &go, now) == OAMR_STATUS_OK);
        CHECK(zb.last_target_raw[0] != 0 && zb.last_target_raw[1] != 0);
        blocked = zb.nonzero_target_blocked;
        now += cases[i].advance_us;
        emit_parts(0u, &cases[i].fresh);
        (void)oamr_zlac_backend_ops.set_wheel_velocities(&zb, &go, now);
        CHECK(zb.last_target_raw[0] == 0 && zb.last_target_raw[1] == 0);
        CHECK(zb.nonzero_target_blocked == blocked + 1u);
        if (zb.nonzero_target_blocked != blocked + 1u) {
            (void)fprintf(stderr, "case \"%s\" was not blocked by the backend\n", cases[i].name);
        }
    }
}

/* "Persistent" TX failure means consecutive: two failures, a success, two failures, and so on
 * must never accumulate into the BUS inhibit, while three in a row must. */
static void isolated_tx_failures_do_not_accumulate_into_a_bus_inhibit(void)
{
    unsigned round;
    const oamr_drive_status_t *st;

    healthy_and_moving_with_grant_all();
    st = oamr_drive_control_status(&ctl);
    for (round = 0u; round < 4u; ++round) {
        tx_fail = true;
        run_ticks(2, true, 0.3f, 0.0f);
        tx_fail = false;
        run_ticks(1, true, 0.3f, 0.0f);
        CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_BUS) == 0u);
    }
    CHECK(st->backend.tx_failures >= 8u);
    /* The inhibit is evaluated at the start of a tick, before that tick's send fails, so the
     * third consecutive failure shows as the BUS inhibit on the following tick. */
    tx_fail = true;
    run_ticks(4, true, 0.3f, 0.0f);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_BUS) != 0u);
    tx_fail = false;
}

static void zd_profile_is_not_implemented(void)
{
    oamr_zd_pwm_encoder_backend_t zd;
    oamr_drive_control_config_t c = ccfg();
    oamr_drive_backend_t be = {&oamr_zd_pwm_encoder_ops, &zd};
    const oamr_drive_status_t *st;
    (void)memset(&zd, 0, sizeof(zd));
    c.configured_profile = OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL,
                                  &test_hooks, 0u) == OAMR_STATUS_OK);
    now = 0u;
    (void)oamr_drive_control_set_command(&ctl, &(oamr_twist_t){0.2f, 0.0f}, 10u);
    CHECK(oamr_drive_control_tick(&ctl, 20u) == OAMR_STATUS_OK);
    st = oamr_drive_control_status(&ctl);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_NOT_IMPLEMENTED) != 0u);
    CHECK(st->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(st->mismatch == OAMR_DRIVE_MISMATCH_BACKEND_CONFIG);
    CHECK(zd.calls > 0u);
}

static void pinned_table_shape(void)
{
    uint8_t n = 0;
    const oamr_zlac_pin_t *t = oamr_zlac_pinned_table(&n);
    uint8_t i;
    unsigned pending = 0;
    CHECK(n > 0u && n <= OAMR_ZLAC_PINNED_MAX && n <= OAMR_CO_UPL_MAX_ENTRIES);
    for (i = 0; i < n; ++i) {
        CHECK(t[i].name != NULL && t[i].source != NULL);
        CHECK(t[i].index != 0x6040u); /* controlword is never even read here */
        if (t[i].kind == OAMR_ZLAC_PIN_PENDING) {
            pending++;
            CHECK(t[i].size == 0u && t[i].mask == 0u);
        } else {
            CHECK(t[i].kind == OAMR_ZLAC_PIN_COMPARE);
            CHECK(t[i].size == 1u || t[i].size == 2u || t[i].size == 4u);
        }
    }
    CHECK(pending == 7u); /* 2000h, 1017h, 6041h, 2026h:05, 2026h:06, 2026h:03, 2030h:02 */
    CHECK(strcmp(oamr_drive_readback_name(OAMR_DRIVE_READBACK_PENDING), "PENDING") == 0);
    CHECK(strcmp(oamr_zlac_pin_result_name(OAMR_ZLAC_PIN_RESULT_MATCH), "MATCH") == 0);
}

int main(void)
{
    RUN(pinned_table_shape);
    RUN(pr1_no_provider_full_drive_never_moves);
    RUN(pending_rulings_keep_readback_pending);
    RUN(mismatch_found_and_named);
    RUN(silent_drive_is_unverified);
    RUN(healthy_granted_moves_with_signs_and_units);
    RUN(feedback_signs_and_odometry);
    RUN(heartbeat_loss_reported_and_disables);
    RUN(drive_restart_rereads_and_rebases);
    RUN(bus_off_and_recovery);
    RUN(fault_statusword_and_emcy);
    RUN(malformed_frames_rejected);
    RUN(implausible_feedback_invalid);
    RUN(bad_backend_config_rejected);
    RUN(tx_failure_counted);
    RUN(transport_health_inhibits_and_requires_new_commands);
    RUN(own_inhibit_bits_stop_motion_when_the_permit_double_grants_everything);
    RUN(each_wheel_with_implausible_feedback_is_inhibited);
    RUN(backend_refuses_a_non_zero_target_when_one_source_is_stale);
    RUN(isolated_tx_failures_do_not_accumulate_into_a_bus_inhibit);
    RUN(zd_profile_is_not_implemented);
    return TEST_END();
}

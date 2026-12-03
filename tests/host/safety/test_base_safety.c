/* SPDX-License-Identifier: MIT */
/*
 * Base safety supervisor against the real ZLAC backend and drive control,
 * with an in-test CiA 402 drive model: it answers SDO uploads from an object
 * dictionary, accepts SDO downloads (6040h, 2000h, 1017h, 2010h), moves its
 * CiA 402 state on controlwords, sends TPDOs only after NMT start, and stops
 * the wheels by itself when its 2000h link-loss time passes without a frame.
 * LANE H DRAFT test evidence.
 */
#include "test_harness.h"

#include "oamr/base_safety.h"
#include "oamr/drive_control.h"
#include "oamr/zlac_backend.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define NODE 1u
#define MAX_TRACE 40000u
#define TICK_US 20000u

/* Statusword patterns (CiA 402). */
#define SW_SWITCH_ON_DISABLED 0x0250u
#define SW_READY 0x0231u
#define SW_SWITCHED_ON 0x0233u
#define SW_OPERATION_ENABLED 0x0237u
#define SW_FAULT 0x0218u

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
static oamr_co_frame_t answers[4];
static unsigned n_answers;

/* Drive model. */
static struct {
    bool operational; /* NMT started */
    bool needs_nmt;   /* TPDOs only when operational */
    uint16_t sw;
    bool abort_writes; /* abort every download but 6040h */
    bool silent;       /* answers nothing, sends nothing */
    uint16_t link_loss_ms;
    uint16_t heartbeat_ms;
    uint32_t saves;
    uint64_t last_rx_us;
    bool link_lost; /* 2000h tripped: wheels stopped by the drive */
    int32_t target[2];
    uint32_t cw_writes;
    uint32_t fault_resets;
} drv;

static uint64_t now;

static void od_set(uint16_t index, uint8_t sub, uint8_t size, uint32_t value)
{
    for (unsigned i = 0; i < n_od; ++i) {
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

static void od_commissioned(void)
{
    uint8_t n = 0;
    const oamr_zlac_pin_t *t = oamr_zlac_pinned_table(&n);
    n_od = 0;
    for (uint8_t i = 0; i < n; ++i) {
        od_set(t[i].index, t[i].subindex, t[i].kind == OAMR_ZLAC_PIN_COMPARE ? t[i].size : 2u,
               t[i].kind == OAMR_ZLAC_PIN_COMPARE ? t[i].expected : 0u);
    }
}

static int32_t get32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                     ((uint32_t)p[3] << 24));
}

static void answer(uint8_t cs, const uint8_t *req, uint32_t value)
{
    oamr_co_frame_t *a = &answers[n_answers++ & 3u];
    (void)memset(a, 0, sizeof(*a));
    a->id = 0x580u + NODE;
    a->dlc = 8u;
    a->data[0] = cs;
    a->data[1] = req[1];
    a->data[2] = req[2];
    a->data[3] = req[3];
    a->data[4] = (uint8_t)value;
    a->data[5] = (uint8_t)(value >> 8);
    a->data[6] = (uint8_t)(value >> 16);
    a->data[7] = (uint8_t)(value >> 24);
}

static void controlword(uint16_t cw)
{
    drv.cw_writes++;
    if ((cw & 0x0080u) != 0u) {
        drv.fault_resets++;
        if (drv.sw == SW_FAULT) {
            drv.sw = SW_SWITCH_ON_DISABLED;
        }
        return;
    }
    if (drv.sw == SW_FAULT) {
        return;
    }
    switch (cw & 0x000Fu) {
    case 0x6u:
        drv.sw = SW_READY;
        break;
    case 0x7u:
        if (drv.sw == SW_READY || drv.sw == SW_SWITCHED_ON || drv.sw == SW_OPERATION_ENABLED) {
            drv.sw = SW_SWITCHED_ON;
        }
        break;
    case 0xFu:
        if (drv.sw == SW_SWITCHED_ON || drv.sw == SW_OPERATION_ENABLED) {
            drv.sw = SW_OPERATION_ENABLED;
            drv.link_lost = false;
        }
        break;
    default:
        drv.sw = SW_SWITCH_ON_DISABLED;
        break;
    }
}

static bool capture_send(void *ctx, const oamr_co_frame_t *f)
{
    (void)ctx;
    if (n_trace < MAX_TRACE) {
        trace[n_trace++] = *f;
    }
    if (drv.silent) {
        return true;
    }
    if (f->id == 0x000u && f->dlc == 2u && f->data[0] == 0x01u && f->data[1] == NODE) {
        drv.operational = true;
        return true;
    }
    if (f->id == 0x300u + NODE && f->dlc == 8u) {
        drv.last_rx_us = now;
        drv.target[0] = get32(&f->data[0]);
        drv.target[1] = get32(&f->data[4]);
        return true;
    }
    if (f->id != 0x600u + NODE) {
        return true;
    }
    drv.last_rx_us = now;
    uint16_t index = (uint16_t)(f->data[1] | (f->data[2] << 8));
    uint8_t sub = f->data[3];
    if ((f->data[0] & 0xE0u) == 0x20u) { /* download */
        uint16_t v = (uint16_t)(f->data[4] | (f->data[5] << 8));
        if (index == 0x6040u) {
            controlword(v);
        } else if (drv.abort_writes) {
            answer(0x80u, f->data, 0x08000020u);
            return true;
        } else if (index == 0x2000u) {
            drv.link_loss_ms = v;
        } else if (index == 0x1017u) {
            drv.heartbeat_ms = v;
        } else if (index == 0x2010u) {
            drv.saves++;
        } else {
            answer(0x80u, f->data, 0x06020000u);
            return true;
        }
        answer(0x60u, f->data, 0u);
        return true;
    }
    for (unsigned i = 0; i < n_od; ++i) {
        if (od[i].index == index && od[i].sub == sub) {
            answer((uint8_t)(0x43u | ((4u - od[i].size) << 2)), f->data, od[i].value);
            return true;
        }
    }
    answer(0x80u, f->data, 0x06020000u);
    return true;
}

/* System under test. */
static oamr_zlac_backend_t zb;
static oamr_drive_control_t ctl;
static oamr_base_safety_t bs;
static oamr_drive_safety_hooks_t hooks;
static oamr_base_safety_inputs_t in;
static bool with_safety;
static bool simulate_rulings;

static bool sdo_free(void *ctx)
{
    return oamr_zlac_backend_sdo_idle((const oamr_zlac_backend_t *)ctx);
}

static void sdo_hold(void *ctx, bool hold)
{
    oamr_zlac_backend_sdo_hold((oamr_zlac_backend_t *)ctx, hold);
}

static oamr_zlac_config_t zcfg(void)
{
    oamr_zlac_config_t c;
    (void)memset(&c, 0, sizeof(c));
    c.node_id = NODE;
    c.left_sign = 1;
    c.right_sign = -1;
    c.units.target_divisor = 1u;
    c.units.feedback_divisor = 10u;
    c.units.max_target_rpm = 1000.0f;
    c.sdo_timeout_us = 50000u;
    c.readback_max_age_us = 5000000u;
    c.heartbeat_timeout_us = 300000u;
    c.feedback_max_age_us = 60000u;
    c.max_feedback_rpm = 1100.0f;
    c.send = capture_send;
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

static void world(bool needs_nmt)
{
    n_trace = 0;
    n_answers = 0;
    (void)memset(&drv, 0, sizeof(drv));
    drv.needs_nmt = needs_nmt;
    drv.sw = SW_SWITCH_ON_DISABLED;
    now = 1000u;
    simulate_rulings = true;
    od_commissioned();
    (void)memset(&in, 0, sizeof(in));
    in.safety_ok_valid = true;
    in.safety_ok = true;
    in.reset_valid = true;
    in.lift_known = true;
    in.bms_ok = true;
    in.wheels_valid = true;
}

/* Simulated rulings, as tests/host/drive/test_zlac_backend.c: every PENDING
 * pin becomes a COMPARE entry the model drive can answer (1018h:01). Without
 * rulings the read-back is PENDING and motion stays denied (test
 * test_open_rulings_deny). */
static oamr_zlac_pin_t ruled_table[OAMR_ZLAC_PINNED_MAX];

static void make_all_compare(void)
{
    od_set(0x1018u, 0x01u, 4u, 0x100u);
    for (uint8_t i = 0; i < zb.n_pins; ++i) {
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

static void start(const oamr_base_safety_cfg_t *cfg)
{
    oamr_zlac_config_t z = zcfg();
    oamr_drive_control_config_t c = ccfg();
    oamr_drive_backend_t be = {&oamr_zlac_backend_ops, &zb};
    const oamr_drive_safety_hooks_t *h = NULL;
    with_safety = cfg != NULL;
    if (cfg != NULL) {
        CHECK(oamr_base_safety_init(&bs, cfg, capture_send, NULL, sdo_free, sdo_hold, &zb,
                                    OAMR_SM_CAUSE_POWER_ON));
        h = oamr_base_safety_hooks(&bs, &hooks);
    }
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &c, be, &z, h, now) ==
          OAMR_STATUS_OK);
    if (simulate_rulings) {
        make_all_compare();
    }
}

static void drive_emits(unsigned tick)
{
    oamr_co_frame_t f;
    unsigned n = n_answers;
    n_answers = 0;
    for (unsigned i = 0; i < n && i < 4u; ++i) {
        if (!with_safety || !oamr_base_safety_on_frame(&bs, &answers[i], now)) {
            (void)oamr_zlac_backend_on_frame(&zb, &answers[i], now);
        }
    }
    if (drv.silent) {
        return;
    }
    if (drv.link_loss_ms != 0u && drv.sw == SW_OPERATION_ENABLED &&
        now - drv.last_rx_us > (uint64_t)drv.link_loss_ms * 1000u) {
        drv.link_lost = true; /* ZLAC stops the wheels on its own */
    }
    bool tpdo = !drv.needs_nmt || drv.operational;
    if (tick % 5u == 0u) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x700u + NODE;
        f.dlc = 1u;
        f.data[0] = tpdo ? 0x05u : 0x7Fu;
        (void)oamr_zlac_backend_on_frame(&zb, &f, now);
    }
    if (tpdo) {
        int32_t v0 = (drv.sw == SW_OPERATION_ENABLED && !drv.link_lost) ? drv.target[0] * 10 : 0;
        int32_t v1 = (drv.sw == SW_OPERATION_ENABLED && !drv.link_lost) ? drv.target[1] * 10 : 0;
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x180u + NODE;
        f.dlc = 8u;
        (void)oamr_zlac_backend_on_frame(&zb, &f, now);
        f.id = 0x280u + NODE;
        for (unsigned b = 0; b < 4u; ++b) {
            f.data[b] = (uint8_t)((uint32_t)v0 >> (8u * b));
            f.data[4u + b] = (uint8_t)((uint32_t)v1 >> (8u * b));
        }
        (void)oamr_zlac_backend_on_frame(&zb, &f, now);
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x380u + NODE;
        f.dlc = 2u;
        f.data[0] = (uint8_t)drv.sw;
        f.data[1] = (uint8_t)(drv.sw >> 8);
        (void)oamr_zlac_backend_on_frame(&zb, &f, now);
        in.wheel_l_rad_s = (float)v0 * 0.01f;
        in.wheel_r_rad_s = (float)v1 * 0.01f;
    }
}

static unsigned tick_no;

static void run(unsigned n, bool command, float v)
{
    oamr_twist_t t = {v, 0.0f};
    for (unsigned i = 0; i < n; ++i) {
        now += TICK_US;
        drive_emits(tick_no++);
        if (command) {
            (void)oamr_drive_control_set_command(&ctl, &t, now);
        }
        if (with_safety) {
            oamr_base_safety_host_heartbeat(&bs, 7u, now);
            oamr_base_safety_estop_diag(&bs, true, now);
            oamr_base_safety_tick(&bs, &in, now);
        }
        CHECK(oamr_drive_control_tick(&ctl, now) == OAMR_STATUS_OK);
    }
}

static unsigned count(uint32_t id, unsigned from)
{
    unsigned n = 0;
    for (unsigned i = from; i < n_trace; ++i) {
        n += trace[i].id == id ? 1u : 0u;
    }
    return n;
}

static unsigned downloads(unsigned from)
{
    unsigned n = 0;
    for (unsigned i = from; i < n_trace; ++i) {
        n += (trace[i].id == 0x600u + NODE && (trace[i].data[0] & 0xE0u) == 0x20u) ? 1u : 0u;
    }
    return n;
}

static unsigned nonzero_targets(unsigned from)
{
    unsigned n = 0;
    for (unsigned i = from; i < n_trace; ++i) {
        if (trace[i].id == 0x300u + NODE &&
            (get32(&trace[i].data[0]) != 0 || get32(&trace[i].data[4]) != 0)) {
            n++;
        }
    }
    return n;
}

static oamr_base_safety_cfg_t enabled_cfg(void)
{
    oamr_base_safety_cfg_t c;
    oamr_base_safety_proposed_config(&c);
    c.motion_enable = true;
    return c;
}

/* Bring to RUN: session, Jetson stop release, UI not stopped, short RESET. */
static void arm(void)
{
    oamr_base_safety_host_session(&bs, 7u, now);
    run(200, false, 0.0f); /* read-back completes */
    oamr_base_safety_host_event(&bs, OAMR_SM_EV_JETSON_STOP_RELEASE, 7u, 1u);
    run(2, false, 0.0f);
    in.reset_high = true;
    run(5, false, 0.0f);
    in.reset_high = false;
    run(5, false, 0.0f);
}

/* ---- Tests ----------------------------------------------------------------
 */

/* Default configuration: the supervisor exists but provides no hooks and
 * sends nothing; the bus trace equals a run with no supervisor at all. */
static void test_options_off_is_pr1(void)
{
    oamr_base_safety_cfg_t def;
    static oamr_co_frame_t pr1[MAX_TRACE];
    unsigned n_pr1;

    world(false);
    start(NULL);
    run(200, true, 0.3f);
    n_pr1 = n_trace;
    (void)memcpy(pr1, trace, sizeof(pr1[0]) * n_pr1);

    world(false);
    oamr_base_safety_default_config(&def);
    start(&def);
    CHECK(oamr_base_safety_hooks(&bs, &hooks) == NULL);
    oamr_base_safety_host_session(&bs, 7u, now);
    in.reset_high = true;
    run(5, true, 0.3f);
    in.reset_high = false;
    run(195, true, 0.3f);
    CHECK(n_trace == n_pr1);
    CHECK(memcmp(trace, pr1, sizeof(pr1[0]) * n_pr1) == 0);
    CHECK(downloads(0) == 0u);
    CHECK(count(0x000u, 0) == 0u);
    CHECK(nonzero_targets(0) == 0u);
}

static void test_full_sequence_reaches_motion(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    run(10, false, 0.0f);
    CHECK(count(0x000u, 0) == 1u); /* one NMT start */
    CHECK(drv.link_loss_ms == 250u);
    CHECK(drv.heartbeat_ms == 100u);
    CHECK(drv.saves == 0u);                 /* 2010h only when asked */
    CHECK(drv.sw == SW_SWITCH_ON_DISABLED); /* no controlword before RUN */
    arm();
    CHECK(bs.sm.state == OAMR_SM_RUN);
    unsigned mark = n_trace;
    run(100, true, 0.3f);
    CHECK(drv.sw == SW_OPERATION_ENABLED);
    CHECK(oamr_base_safety_drive_enabled(&bs));
    CHECK(nonzero_targets(mark) > 0u);
    CHECK(bs.sm.reasons_n == 0u || bs.sm.state == OAMR_SM_RUN);
}

static void test_unknown_denies_lift_state(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    arm();
    in.lift_known = false;
    unsigned mark = n_trace;
    run(100, true, 0.3f);
    CHECK(nonzero_targets(mark) == 0u);
    in.lift_known = true;
    in.lift_moving = true;
    mark = n_trace;
    run(50, true, 0.3f);
    CHECK(nonzero_targets(mark) == 0u);
}

static void test_safety_ok_low_stops_and_disables(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    arm();
    run(100, true, 0.3f);
    CHECK(drv.sw == SW_OPERATION_ENABLED);
    in.safety_ok = false;
    run(1, true, 0.3f);
    CHECK(bs.sm.state == OAMR_SM_LOCKED);
    unsigned mark = n_trace;
    run(20, true, 0.3f);
    CHECK(nonzero_targets(mark) == 0u);
    CHECK(drv.sw == SW_READY); /* shutdown sent, never left enabled */
    /* SAFETY_OK back high does not move anything without a new RESET. */
    in.safety_ok = true;
    mark = n_trace;
    run(100, true, 0.3f);
    CHECK(bs.sm.state == OAMR_SM_LOCKED);
    CHECK(nonzero_targets(mark) == 0u);
}

static void test_command_stale_zeroes(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    arm();
    run(100, true, 0.3f);
    CHECK(nonzero_targets(n_trace - 20u) > 0u);
    run(15, false, 0.0f); /* > 200 ms without a command */
    unsigned mark = n_trace;
    run(10, false, 0.0f);
    CHECK(nonzero_targets(mark) == 0u);
    CHECK(bs.sm.state == OAMR_SM_RUN); /* C1: RUN kept, motor zero */
}

static void test_drive_fault_needs_reset(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    arm();
    run(100, true, 0.3f);
    drv.sw = SW_FAULT;
    run(5, true, 0.3f);
    CHECK(bs.sm.state == OAMR_SM_LOCKED);
    unsigned resets = drv.fault_resets;
    unsigned mark = n_trace;
    run(100, true, 0.3f);
    CHECK(drv.fault_resets == resets); /* no automatic fault reset */
    CHECK(nonzero_targets(mark) == 0u);
    in.reset_high = true;
    run(5, true, 0.3f);
    in.reset_high = false;
    run(5, true, 0.3f);
    CHECK(drv.fault_resets == resets + 1u);
    run(100, true, 0.3f);
    CHECK(bs.sm.state == OAMR_SM_RUN);
    CHECK(drv.sw == SW_OPERATION_ENABLED);
}

static void test_param_write_refused_denies(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    drv.abort_writes = true;
    start(&c);
    run(20, false, 0.0f);
    unsigned dl = downloads(0);
    run(50, false, 0.0f);
    CHECK(downloads(0) == dl); /* no retry storm */
    arm();
    unsigned mark = n_trace;
    run(100, true, 0.3f);
    CHECK(bs.sm.state != OAMR_SM_RUN);
    CHECK(nonzero_targets(mark) == 0u);
    CHECK(drv.sw != SW_OPERATION_ENABLED);
}

static void test_drive_timeout_controller_side(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    c.link_loss_ms = 0u;
    c.heartbeat_ms = 0u;
    world(false);
    start(&c);
    arm();
    /* Drive ignores enable: freeze the model in READY. */
    drv.sw = SW_READY;
    uint32_t before = bs.drive_timeouts;
    od_set(0x6040u, 0u, 2u, 0u);
    for (unsigned i = 0; i < 40u; ++i) {
        run(1, true, 0.3f);
        if (drv.sw != SW_READY) {
            drv.sw = SW_READY;
        }
    }
    CHECK(bs.drive_timeouts > before);
    CHECK(bs.sm.state == OAMR_SM_LOCKED);
}

static void test_link_loss_stops_drive(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    arm();
    run(100, true, 0.3f);
    CHECK(!drv.link_lost);
    /* Controller goes quiet (hang): no tick, nothing sent for 300 ms. */
    now += 300000u;
    drive_emits(tick_no++);
    CHECK(drv.link_lost);
}

static void test_reset_held_is_input_invalid(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    oamr_base_safety_host_session(&bs, 7u, now);
    run(5, false, 0.0f);
    oamr_base_safety_host_event(&bs, OAMR_SM_EV_JETSON_STOP_RELEASE, 7u, 1u);
    in.reset_high = true;
    run(110, false, 0.0f); /* 2.2 s */
    in.reset_high = false;
    run(10, false, 0.0f);
    CHECK(bs.sm.state == OAMR_SM_LOCKED);
    CHECK((bs.sm.cond & OAMR_SM_C_RESET_SEEN) == 0u);
}

static void test_replay_and_old_session_rejected(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    oamr_base_safety_host_session(&bs, 7u, now);
    run(5, false, 0.0f);
    oamr_base_safety_host_event(&bs, OAMR_SM_EV_JETSON_STOP_RELEASE, 6u, 9u); /* old session */
    run(1, false, 0.0f);
    CHECK((bs.sm.cond & OAMR_SM_C_JETSON_STOP) != 0u);
    oamr_base_safety_host_event(&bs, OAMR_SM_EV_JETSON_STOP_RELEASE, 7u, 3u);
    run(1, false, 0.0f);
    CHECK((bs.sm.cond & OAMR_SM_C_JETSON_STOP) == 0u);
    oamr_base_safety_host_event(&bs, OAMR_SM_EV_UI_STOP, 7u, 4u);
    run(1, false, 0.0f);
    oamr_base_safety_host_event(&bs, OAMR_SM_EV_UI_RESUME, 7u, 3u); /* replay */
    run(1, false, 0.0f);
    CHECK((bs.sm.cond & OAMR_SM_C_UI_STOP) != 0u);
}

static void test_host_lost_locks(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    start(&c);
    arm();
    run(50, true, 0.3f);
    CHECK(bs.sm.state == OAMR_SM_RUN);
    oamr_base_safety_host_session(&bs, 8u, now); /* heartbeats of 7 now ignored */
    run(40, true, 0.3f);
    CHECK(bs.sm.state == OAMR_SM_LOCKED);
}

static void test_open_rulings_deny(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    world(true);
    simulate_rulings = false;
    start(&c);
    arm();
    unsigned mark = n_trace;
    run(200, true, 0.3f);
    CHECK(bs.sm.state == OAMR_SM_LOCKED);
    CHECK(nonzero_targets(mark) == 0u);
    CHECK(drv.sw != SW_OPERATION_ENABLED);
}

static void test_misconfigured_fails_closed(void)
{
    oamr_base_safety_cfg_t c = enabled_cfg();
    c.cmd_timeout_us = 0u;
    world(true);
    CHECK(!oamr_base_safety_init(&bs, &c, capture_send, NULL, sdo_free, sdo_hold, &zb, 0u));
    CHECK(oamr_base_safety_hooks(&bs, &hooks) == NULL);
    c = enabled_cfg();
    CHECK(!oamr_base_safety_init(&bs, &c, capture_send, NULL, NULL, NULL, NULL, 0u));
}

int main(void)
{
    RUN(test_options_off_is_pr1);
    RUN(test_full_sequence_reaches_motion);
    RUN(test_unknown_denies_lift_state);
    RUN(test_safety_ok_low_stops_and_disables);
    RUN(test_command_stale_zeroes);
    RUN(test_drive_fault_needs_reset);
    RUN(test_param_write_refused_denies);
    RUN(test_drive_timeout_controller_side);
    RUN(test_link_loss_stops_drive);
    RUN(test_reset_held_is_input_invalid);
    RUN(test_replay_and_old_session_rejected);
    RUN(test_host_lost_locks);
    RUN(test_open_rulings_deny);
    RUN(test_misconfigured_fails_closed);
    return TEST_END();
}

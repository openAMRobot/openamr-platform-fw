/* SPDX-License-Identifier: MIT */
/* Option B input handling (RC2-F03, item 5): timer wrap at both ends of each
 * counter through the backend, inversion per wheel, count-jump rejection,
 * invalid tuning rejected at configure, stale and reconnecting /cmd_vel
 * through the test provider. Injected clock throughout. */
#include "oamr/zd_app.h"

#include "test_harness.h"

#include <math.h>
#include <string.h>

static oamr_zd_app_t app;
static oamr_zd_test_provider_t prov;
static oamr_drive_safety_hooks_t hooks;
static uint64_t now;
static uint32_t raw[2];

static bool read_counter(void *ctx, uint8_t w, uint32_t *out_raw)
{
    (void)ctx;
    /* TIM3 (left) is 16 bits wide: the fake shows what the timer would. */
    *out_raw = (w == 0u) ? (raw[w] & 0xFFFFu) : raw[w];
    return true;
}

static void setup(bool provider)
{
    now = 1000u;
    (void)memset(&prov, 0, sizeof(prov));
    (void)memset(&hooks, 0, sizeof(hooks));
    prov.app = &app;
    prov.timeout_us = OAMR_ZD_LAB_COMMAND_TIMEOUT_US;
    prov.enable_outputs = true;
    prov.use_host_watchdog = true;
    oamr_zd_test_provider_hooks(&prov, &hooks);
    CHECK(oamr_zd_app_init(&app, read_counter, NULL, NULL, 1000u, provider ? &hooks : NULL,
                           now) == OAMR_STATUS_OK);
}

static void tick(void)
{
    now += 20000u;
    CHECK(oamr_zd_app_tick(&app, now) == OAMR_STATUS_OK);
}

/* Lab config: left TIM3 16-bit inverted, right TIM23 32-bit not inverted. */
static void wrap_both_ends_through_backend(void)
{
    int32_t p0;
    int32_t p1;
    setup(false);
    raw[0] = 0xFFF0u;      /* near the top of 16 bits */
    raw[1] = 0xFFFFFFF0u;  /* near the top of 32 bits */
    tick();
    p0 = app.backend.st.position[0];
    p1 = app.backend.st.position[1];
    raw[0] = 0x0010u; /* up through the top: +32 raw */
    raw[1] = 0x00000010u;
    tick();
    CHECK(app.backend.st.position[0] - p0 == -32); /* left inverted */
    CHECK(app.backend.st.position[1] - p1 == 32);
    CHECK(app.backend.quad[0].wraps == 1u && app.backend.quad[1].wraps == 1u);
    raw[0] = 0xFFF8u; /* down through the bottom: -24 raw */
    raw[1] = 0xFFFFFFF8u;
    tick();
    CHECK(app.backend.st.position[0] - p0 == -8);
    CHECK(app.backend.st.position[1] - p1 == 8);
    CHECK(app.backend.quad[0].wraps == 2u && app.backend.quad[1].wraps == 2u);
    CHECK(app.backend.st.valid[0] && app.backend.st.valid[1]);
    CHECK(app.backend.st.suspect[0] == 0u && app.backend.st.suspect[1] == 0u);
}

/* Inversion per wheel: encoder sign and motor sign are independent. */
static void inversion_per_wheel(void)
{
    oamr_zd_quad_t q;
    oamr_zd_quad_config_t c = {16u, false, 512u};
    oamr_zd_wheel_out_t o;
    uint8_t inv;
    for (inv = 0u; inv < 2u; ++inv) {
        c.invert = (inv != 0u);
        CHECK(oamr_zd_quad_init(&q, &c) == OAMR_STATUS_OK);
        (void)oamr_zd_quad_update(&q, 1000u, 0u);
        (void)oamr_zd_quad_update(&q, 1100u, 20000u);
        CHECK(q.position == (c.invert ? -100 : 100));
    }
    o = oamr_zd_output_plan(500.0f, 1000.0f, 1000u, false);
    CHECK(o.dir == OAMR_ZD_DIR_FWD);
    o = oamr_zd_output_plan(500.0f, 1000.0f, 1000u, true);
    CHECK(o.dir == OAMR_ZD_DIR_REV);
    /* Lab config: only the left encoder and only the right motor inverted. */
    setup(false);
    CHECK(app.backend_cfg.quad[0].invert && !app.backend_cfg.quad[1].invert);
    CHECK(!app.backend.out.motor_invert[0] && app.backend.out.motor_invert[1]);
    raw[0] = 100u;
    raw[1] = 100u;
    tick();
    raw[0] = 150u;
    raw[1] = 150u;
    tick();
    CHECK(app.backend.st.position[0] == -50 && app.backend.st.position[1] == 50);
}

static void count_jump_rejected(void)
{
    int32_t p;
    setup(false);
    raw[0] = 0u;
    raw[1] = 0u;
    tick();
    raw[0] = 100u;
    raw[1] = 100u;
    tick();
    p = app.backend.st.position[1];
    raw[1] = 100u + OAMR_ZD_LAB_MAX_DELTA_COUNTS + 1u; /* one above the limit */
    tick();
    CHECK(app.backend.st.position[1] == p); /* dropped */
    CHECK(!app.backend.st.valid[1]);
    CHECK(app.backend.quad[1].jumps == 1u);
    CHECK((app.backend.st.suspect[1] & OAMR_ZD_SUSPECT_JUMP) != 0u);
    /* Exactly at the limit is accepted on the other wheel. */
    raw[0] = 100u + OAMR_ZD_LAB_MAX_DELTA_COUNTS;
    tick();
    CHECK(app.backend.quad[0].jumps == 0u);
    CHECK(app.backend.st.suspect[0] == 0u);
}

static void invalid_tuning_rejected_at_configure(void)
{
    oamr_zd_backend_config_t c;
    oamr_zd_backend_config_t base;
    oamr_zd_output_log_t l;
    oamr_zd_wheel_t w;
    oamr_zd_lab_backend_config(&base);
    oamr_zd_output_log_init(&l);
    base.output = oamr_zd_output_log_ops(&l);
    base.read_counter = read_counter;
    base.pwm_period = 1000u;
    CHECK(oamr_zd_backend_config_valid(&base));
    c = base;
    c.wheel[0].tuning.kp = NAN;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c = base;
    c.wheel[1].tuning.ki = -0.1f;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c = base;
    c.wheel[0].tuning.kd = -1.0f;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c = base;
    c.wheel[1].tuning.kff = INFINITY;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c = base;
    c.control_period_us = 0u;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c = base;
    c.pwm_period = 0u;
    CHECK(!oamr_zd_backend_config_valid(&c));
    c = base;
    c.wheel[0].tuning.pwm_max = 0.0f;
    CHECK(!oamr_zd_backend_config_valid(&c));
    /* The wheel loop refuses the same values at init. */
    c = base;
    c.wheel[0].tuning.kp = -2.0f;
    CHECK(oamr_zd_wheel_init(&w, &c.wheel[0]) == OAMR_STATUS_INVALID);
    /* At run time through /debug/tune: nothing applied. */
    setup(false);
    CHECK(oamr_zd_app_tune(&app, NAN, 0.1, 0.1, 0, 0, 0) == OAMR_STATUS_INVALID);
    CHECK(oamr_zd_app_tune(&app, -1.0, 0.1, 0.1, 0, 0, 0) == OAMR_STATUS_INVALID);
    CHECK(app.backend.wheel[0].pid.kp == OAMR_ZD_LAB_KP);
}

/* Stale and reconnecting /cmd_vel through the test provider. */
static void stale_and_reconnect_cmd_vel(void)
{
    uint32_t i;
    setup(true);
    raw[0] = 30000u;
    raw[1] = 30000u;
    oamr_zd_app_host_link(&app, true, now);
    for (i = 0u; i < 5u; ++i) {
        raw[0] -= 20u; /* left inverted: moving forward */
        raw[1] += 20u;
        oamr_zd_app_host_activity(&app, now);
        CHECK(oamr_zd_app_cmd_vel(&app, 0.2, 0, 0, 0, 0, 0, now) ==
              OAMR_ZD_CMD_ACCEPTED);
        tick();
    }
    CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    oamr_zd_app_host_activity(&app, now);
    /* Link lost: no command. After 500 ms the command is stale, the outputs
     * go to zero, one STALE entry is logged. */
    oamr_zd_app_host_link(&app, false, now);
    for (i = 0u; i < 25u; ++i) {
        raw[0] -= 20u;
        raw[1] += 20u;
        tick();
    }
    CHECK((oamr_drive_control_status(&app.ctl)->inhibit & OAMR_DRIVE_INHIBIT_COMMAND) != 0u);
    CHECK(app.log.state[0].compare == 0u && app.log.state[1].compare == 0u);
    CHECK(app.log.by_event[OAMR_ZD_EVT_CMD_STALE] == 1u);
    CHECK(app.log.by_event[OAMR_ZD_EVT_HOST_DOWN] == 1u);
    /* Reconnect alone moves nothing. */
    oamr_zd_app_host_link(&app, true, now);
    CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(app.log.by_event[OAMR_ZD_EVT_HOST_UP] == 2u);
    /* A stamp older than the timeout after reconnect is still stale. */
    oamr_zd_app_host_activity(&app, now);
    (void)oamr_zd_app_cmd_vel(&app, 0.2, 0, 0, 0, 0, 0, now - 300000u);
    CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_DISABLED);
    /* A fresh command after deliberate re-enable drives again. */
    CHECK(oamr_zd_app_reenable(&app, now));
    oamr_zd_app_host_activity(&app, now);
    (void)oamr_zd_backend_rearm_outputs(&app.backend, now);
    oamr_zd_backend_enable_outputs(&app.backend, true, now);
    for (i = 0u; i < 5u; ++i) {
        raw[0] -= 20u;
        raw[1] += 20u;
        (void)oamr_zd_app_cmd_vel(&app, 0.2, 0, 0, 0, 0, 0, now);
        tick();
    }
    CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
}

static void session_loss_requires_deliberate_reenable(void)
{
    uint32_t i;
    setup(true);
    raw[0] = 30000u;
    raw[1] = 30000u;
    oamr_zd_app_host_link(&app, true, now);
    for (i = 0u; i < 5u; ++i) {
        raw[0] -= 20u;
        raw[1] += 20u;
        oamr_zd_app_host_activity(&app, now);
        (void)oamr_zd_app_cmd_vel(&app, 0.2, 0, 0, 0, 0, 0, now);
        tick();
    }
    CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    oamr_zd_app_host_link(&app, false, now);
    CHECK(!app.backend.out.enabled);
    CHECK(app.log.state[0].compare == 0u && app.log.state[1].compare == 0u);

    /* A short loss below 2 s permits a fresh command after reconnection. */
    CHECK(oamr_zd_app_reenable(&app, now));
    now += 1900000u;
    oamr_zd_app_host_activity(&app, now);
    CHECK(!app.host_loss_latched);
    for (i = 0u; i < 5u; ++i) {
        raw[0] -= 20u;
        raw[1] += 20u;
        (void)oamr_zd_app_cmd_vel(&app, 0.2, 0, 0, 0, 0, 0, now);
        tick();
    }
    CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_TARGETS_PASSED);

    /* Beyond 2 s, reconnect and commands alone cannot resume. */
    now += 2100000u;
    CHECK(!oamr_zd_app_host_permitted(&app, now));
    tick();
    CHECK(app.host_loss_latched);
    oamr_zd_app_host_link(&app, true, now);
    for (i = 0u; i < 5u; ++i) {
        raw[0] -= 20u;
        raw[1] += 20u;
        (void)oamr_zd_app_cmd_vel(&app, 0.2, 0, 0, 0, 0, 0, now);
        tick();
        CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_DISABLED);
    }
    CHECK(oamr_zd_app_reenable(&app, now));
    (void)oamr_zd_backend_rearm_outputs(&app.backend, now);
    tick(); /* one fresh encoder observation after rearm */
    oamr_zd_backend_enable_outputs(&app.backend, true, now);
    for (i = 0u; i < 5u; ++i) {
        raw[0] -= 20u;
        raw[1] += 20u;
        oamr_zd_app_host_activity(&app, now);
        (void)oamr_zd_app_cmd_vel(&app, 0.2, 0, 0, 0, 0, 0, now);
        tick();
    }
    CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
}

int main(void)
{
    RUN(wrap_both_ends_through_backend);
    RUN(inversion_per_wheel);
    RUN(count_jump_rejected);
    RUN(invalid_tuning_rejected_at_configure);
    RUN(stale_and_reconnect_cmd_vel);
    RUN(session_loss_requires_deliberate_reenable);
    return TEST_END();
}

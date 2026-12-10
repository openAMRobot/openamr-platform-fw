/* SPDX-License-Identifier: MIT */
/*
 * Drive control tick against a fake backend that exists only in this test.
 * The fake proves a second backend fits the core with no core change, and
 * lets every safety-hook path be driven exactly. The hook implementations
 * here are test doubles, not a permit provider.
 */
#include "test_harness.h"

#include "oamr/drive_control.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint32_t inhibit;
    oamr_drive_readback_state_t readback;
    bool feedback_valid;
    float fb_left;
    float fb_right;
    oamr_wheel_speeds_t last_set;
    uint32_t set_calls;
    uint32_t nonzero_sets;
    oamr_drive_counts_t counts;
    oamr_drive_fault_report_t pending[4];
    uint32_t n_pending;
    bool init_fails;
} fake_backend_t;

static oamr_status_t fk_init(void *ctx, const void *config, uint64_t now_us)
{
    fake_backend_t *f = (fake_backend_t *)ctx;
    (void)config;
    (void)now_us;
    return f->init_fails ? OAMR_STATUS_INVALID : OAMR_STATUS_OK;
}

static oamr_status_t fk_configure(void *ctx, uint64_t now_us)
{
    (void)ctx;
    (void)now_us;
    return OAMR_STATUS_OK;
}

static oamr_status_t fk_poll(void *ctx, uint64_t now_us)
{
    (void)ctx;
    (void)now_us;
    return OAMR_STATUS_OK;
}

static oamr_status_t fk_set(void *ctx, const oamr_wheel_speeds_t *w, uint64_t now_us)
{
    fake_backend_t *f = (fake_backend_t *)ctx;
    (void)now_us;
    f->last_set = *w;
    f->set_calls += 1u;
    if (w->left_rad_s != 0.0f || w->right_rad_s != 0.0f) {
        f->nonzero_sets += 1u;
    }
    return OAMR_STATUS_OK;
}

static oamr_status_t fk_state(void *ctx, uint64_t now_us, oamr_drive_backend_state_t *st)
{
    fake_backend_t *f = (fake_backend_t *)ctx;
    (void)now_us;
    (void)memset(st, 0, sizeof(*st));
    st->profile = OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER;
    st->inhibit = f->inhibit;
    st->readback = f->readback;
    st->heartbeat_alive = true;
    st->statusword_valid = true;
    st->left.valid = f->feedback_valid;
    st->right.valid = f->feedback_valid;
    st->left.rad_s = f->fb_left;
    st->right.rad_s = f->fb_right;
    return OAMR_STATUS_OK;
}

static oamr_status_t fk_counts(void *ctx, oamr_drive_counts_t *c)
{
    *c = ((fake_backend_t *)ctx)->counts;
    return OAMR_STATUS_OK;
}

static bool fk_pop(void *ctx, oamr_drive_fault_report_t *r)
{
    fake_backend_t *f = (fake_backend_t *)ctx;
    if (f->n_pending == 0u) {
        return false;
    }
    *r = f->pending[0];
    (void)memmove(&f->pending[0], &f->pending[1], sizeof(f->pending[0]) * (f->n_pending - 1u));
    f->n_pending -= 1u;
    return true;
}

/* A second backend that is not the ZLAC one: posed as the zd profile. */
static const oamr_drive_backend_ops_t fake_ops = {
    OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, "fake", fk_init, fk_configure, fk_poll, fk_set,
    fk_state, fk_counts, fk_pop};

typedef struct {
    oamr_drive_permit_t answer;
    uint32_t permit_calls;
    oamr_drive_safety_view_t last_view;
    uint64_t fresh_limit_us;
    uint32_t fresh_calls;
    uint32_t faults;
    oamr_drive_fault_kind_t last_fault;
    uint32_t requests;
    oamr_drive_state_request_t last_request;
} hooks_ctx_t;

static oamr_drive_permit_t h_permit(void *ctx, const oamr_drive_safety_view_t *view)
{
    hooks_ctx_t *h = (hooks_ctx_t *)ctx;
    h->permit_calls += 1u;
    h->last_view = *view;
    return h->answer;
}

static bool h_fresh(void *ctx, uint64_t command_us, uint64_t now_us)
{
    hooks_ctx_t *h = (hooks_ctx_t *)ctx;
    h->fresh_calls += 1u;
    return command_us != 0u && now_us >= command_us && now_us - command_us <= h->fresh_limit_us;
}

static void h_fault(void *ctx, const oamr_drive_fault_report_t *r)
{
    hooks_ctx_t *h = (hooks_ctx_t *)ctx;
    h->faults += 1u;
    h->last_fault = r->kind;
}

static void h_request(void *ctx, oamr_drive_state_request_t req)
{
    hooks_ctx_t *h = (hooks_ctx_t *)ctx;
    h->requests += 1u;
    h->last_request = req;
}

static oamr_drive_control_config_t control_cfg(void)
{
    oamr_drive_control_config_t c;
    (void)memset(&c, 0, sizeof(c));
    c.configured_profile = OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER;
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
    c.odometry.max_delta_counts = 10000u;
    return c;
}

static fake_backend_t fb;
static hooks_ctx_t hc;
static oamr_drive_safety_hooks_t hooks;
static oamr_drive_control_t ctl;

static void setup(bool with_hooks, oamr_drive_permit_t answer)
{
    oamr_drive_control_config_t c = control_cfg();
    oamr_drive_backend_t be;
    (void)memset(&fb, 0, sizeof(fb));
    (void)memset(&hc, 0, sizeof(hc));
    fb.readback = OAMR_DRIVE_READBACK_MATCH;
    fb.feedback_valid = true;
    hc.answer = answer;
    hc.fresh_limit_us = 100000u;
    hooks.ctx = &hc;
    hooks.permit = h_permit;
    hooks.command_fresh = h_fresh;
    hooks.report_fault = h_fault;
    hooks.request_state = h_request;
    be.ops = &fake_ops;
    be.ctx = &fb;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL,
                                  with_hooks ? &hooks : NULL, 1000u) == OAMR_STATUS_OK);
}

static void drive_ticks(int n, uint64_t *now, bool refresh_command, oamr_twist_t cmd)
{
    int i;
    for (i = 0; i < n; ++i) {
        *now += 20000u;
        if (refresh_command) {
            CHECK(oamr_drive_control_set_command(&ctl, &cmd, *now) == OAMR_STATUS_OK);
        }
        CHECK(oamr_drive_control_tick(&ctl, *now) == OAMR_STATUS_OK);
    }
}

static void no_provider_means_zero_targets_always(void)
{
    oamr_twist_t cmd = {0.4f, 0.0f};
    uint64_t now = 1000u;
    const oamr_drive_status_t *st;
    setup(false, OAMR_DRIVE_PERMIT_GRANTED);
    drive_ticks(100, &now, true, cmd);
    st = oamr_drive_control_status(&ctl);
    CHECK(fb.set_calls == 100u);
    CHECK(fb.nonzero_sets == 0u);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_NO_PROVIDER) != 0u);
    CHECK(st->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(st->computed.left_rad_s > 0.0f); /* status still shows the would-be target */
    CHECK(st->sent.left_rad_s == 0.0f);
}

static void permit_denied_means_zero(void)
{
    oamr_twist_t cmd = {0.4f, 0.0f};
    uint64_t now = 1000u;
    setup(true, OAMR_DRIVE_PERMIT_DENIED);
    drive_ticks(50, &now, true, cmd);
    CHECK(hc.permit_calls == 50u);
    CHECK(fb.nonzero_sets == 0u);
    CHECK(hc.last_view.inhibit == 0u);
    CHECK(hc.last_view.readback_all_match);
}

static void permit_value_other_than_granted_is_denied(void)
{
    oamr_twist_t cmd = {0.4f, 0.0f};
    uint64_t now = 1000u;
    setup(true, (oamr_drive_permit_t)1);
    drive_ticks(10, &now, true, cmd);
    CHECK(fb.nonzero_sets == 0u);
    CHECK(oamr_drive_control_status(&ctl)->permit == OAMR_DRIVE_PERMIT_DENIED);
}

static void granted_fresh_and_healthy_passes_limited_targets(void)
{
    oamr_twist_t cmd = {0.6f, 0.0f}; /* above the ceiling */
    uint64_t now = 1000u;
    const oamr_drive_status_t *st;
    setup(true, OAMR_DRIVE_PERMIT_GRANTED);
    drive_ticks(1, &now, true, cmd);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
    /* First tick: 0.5 m/s2 * 20 ms = 0.01 m/s. */
    CHECK(fabsf(fb.last_set.left_rad_s - 0.01f / 0.098f) < 1e-4f);
    drive_ticks(200, &now, true, cmd);
    CHECK(fabsf(fb.last_set.left_rad_s * 0.098f - 0.5f) < 1e-5f); /* 0.6 -> 0.5 */
    CHECK(st->clamped > 0u);
    CHECK(hc.requests == 1u && hc.last_request == OAMR_DRIVE_REQ_OPERATION_ENABLED);
}

static void stale_command_gives_zero_and_rate_limiter_restarts(void)
{
    oamr_twist_t cmd = {0.3f, 0.0f};
    uint64_t now = 1000u;
    setup(true, OAMR_DRIVE_PERMIT_GRANTED);
    drive_ticks(100, &now, true, cmd);
    CHECK(fb.last_set.left_rad_s > 0.0f);
    /* No new command for 6 ticks (120 ms > 100 ms freshness of the double). */
    drive_ticks(6, &now, false, cmd);
    CHECK(fb.last_set.left_rad_s == 0.0f);
    CHECK((oamr_drive_control_status(&ctl)->inhibit & OAMR_DRIVE_INHIBIT_COMMAND) != 0u);
    CHECK(hc.last_request == OAMR_DRIVE_REQ_DISABLED);
    /* Command comes back: ramp starts from zero, no step. */
    drive_ticks(1, &now, true, cmd);
    CHECK(fabsf(fb.last_set.left_rad_s - 0.01f / 0.098f) < 1e-4f);
}

static void missing_command_fresh_hook_means_zero(void)
{
    oamr_twist_t cmd = {0.3f, 0.0f};
    uint64_t now = 1000u;
    setup(true, OAMR_DRIVE_PERMIT_GRANTED);
    hooks.command_fresh = NULL;
    drive_ticks(20, &now, true, cmd);
    CHECK(fb.nonzero_sets == 0u);
    hooks.command_fresh = h_fresh;
}

static void granted_with_backend_inhibit_is_overridden(void)
{
    oamr_twist_t cmd = {0.3f, 0.0f};
    uint64_t now = 1000u;
    const oamr_drive_status_t *st;
    setup(true, OAMR_DRIVE_PERMIT_GRANTED);
    fb.inhibit = OAMR_DRIVE_INHIBIT_HEARTBEAT;
    drive_ticks(10, &now, true, cmd);
    st = oamr_drive_control_status(&ctl);
    CHECK(fb.nonzero_sets == 0u);
    CHECK(st->permit_overridden == 10u);
    CHECK((hc.last_view.inhibit & OAMR_DRIVE_INHIBIT_HEARTBEAT) != 0u);
}

static void profile_mismatch_inhibits_and_reports(void)
{
    oamr_drive_control_config_t c = control_cfg();
    oamr_drive_backend_t be = {&fake_ops, &fb};
    oamr_twist_t cmd = {0.3f, 0.0f};
    uint64_t now = 1000u;
    const oamr_drive_status_t *st;
    (void)memset(&fb, 0, sizeof(fb));
    fb.readback = OAMR_DRIVE_READBACK_MATCH;
    fb.feedback_valid = true;
    hc.answer = OAMR_DRIVE_PERMIT_GRANTED;
    hc.fresh_limit_us = 100000u;
    c.configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN; /* robot config says A */
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL, &hooks,
                                  0u) == OAMR_STATUS_OK);
    drive_ticks(10, &now, true, cmd);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->mismatch == OAMR_DRIVE_MISMATCH_PROFILE);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_PROFILE) != 0u);
    CHECK(fb.nonzero_sets == 0u);
    CHECK(strcmp(oamr_drive_mismatch_name(st->mismatch), "profile") == 0);
    /* Build profile and backend disagree. */
    c.configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &c, be, NULL, &hooks,
                                  0u) == OAMR_STATUS_OK);
    CHECK(oamr_drive_control_status(&ctl)->mismatch == OAMR_DRIVE_MISMATCH_BACKEND_PROFILE);
}

static void bad_limits_or_geometry_inhibit(void)
{
    oamr_drive_control_config_t c = control_cfg();
    oamr_drive_backend_t be = {&fake_ops, &fb};
    oamr_twist_t cmd = {0.3f, 0.0f};
    uint64_t now = 1000u;
    c.limits.max_linear_mps = 0.6f; /* configuration may not raise the ceiling */
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL, &hooks,
                                  0u) == OAMR_STATUS_OK);
    drive_ticks(10, &now, true, cmd);
    CHECK(oamr_drive_control_status(&ctl)->mismatch == OAMR_DRIVE_MISMATCH_LIMITS);
    CHECK(fb.nonzero_sets == 0u);
    c = control_cfg();
    c.geometry.track_m = 0.0f;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL, &hooks,
                                  0u) == OAMR_STATUS_OK);
    CHECK(oamr_drive_control_status(&ctl)->mismatch == OAMR_DRIVE_MISMATCH_GEOMETRY);
    c = control_cfg();
    c.odometry.geometry.track_m = 0.46f;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL, &hooks,
                                  0u) == OAMR_STATUS_OK);
    CHECK(oamr_drive_control_status(&ctl)->mismatch == OAMR_DRIVE_MISMATCH_ODOMETRY);
    c = control_cfg();
    fb.init_fails = true;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL, &hooks,
                                  0u) == OAMR_STATUS_OK);
    CHECK(oamr_drive_control_status(&ctl)->mismatch == OAMR_DRIVE_MISMATCH_BACKEND_CONFIG);
    fb.init_fails = false;
}

static void commands_validated(void)
{
    oamr_twist_t ok = {0.1f, 0.0f};
    oamr_twist_t bad = {NAN, 0.0f};
    setup(true, OAMR_DRIVE_PERMIT_GRANTED);
    CHECK(oamr_drive_control_set_command(&ctl, &bad, 5u) == OAMR_STATUS_INVALID);
    CHECK(oamr_drive_control_set_command(&ctl, &ok, 0u) == OAMR_STATUS_INVALID);
    CHECK(oamr_drive_control_set_command(&ctl, &ok, 100u) == OAMR_STATUS_OK);
    CHECK(oamr_drive_control_set_command(&ctl, &ok, 50u) == OAMR_STATUS_STALE);
    CHECK(oamr_drive_control_status(&ctl)->commands_rejected == 3u);
}

static void faults_forwarded_once_and_odometry_rebased(void)
{
    oamr_twist_t cmd = {0.0f, 0.0f};
    uint64_t now = 1000u;
    const oamr_drive_status_t *st;
    setup(true, OAMR_DRIVE_PERMIT_DENIED);
    fb.counts.valid = true;
    fb.counts.seq = 1u;
    drive_ticks(1, &now, true, cmd);
    fb.counts.seq = 2u;
    fb.counts.sample_us = now - 1u;
    fb.counts.left = 4096;
    fb.counts.right = 4096;
    drive_ticks(1, &now, true, cmd);
    st = oamr_drive_control_status(&ctl);
    CHECK(fabs(st->pose.x_m - 2.0 * 3.141592653589793 * 0.098) < 1e-5);
    CHECK(st->odometry_valid);
    CHECK(st->odometry_sample_us == fb.counts.sample_us);
    drive_ticks(1, &now, true, cmd);
    CHECK(st->odometry_valid && st->odometry_sample_us == fb.counts.sample_us);
    fb.counts.valid = false;
    drive_ticks(1, &now, true, cmd);
    CHECK(!st->odometry_valid);
    fb.counts.valid = true; /* a duplicate cannot restore validity */
    drive_ticks(1, &now, true, cmd);
    CHECK(!st->odometry_valid);
    fb.pending[0].kind = OAMR_DRIVE_FAULT_DRIVE_RESTART;
    fb.pending[1].kind = OAMR_DRIVE_FAULT_HEARTBEAT_LOST;
    fb.n_pending = 2u;
    drive_ticks(1, &now, true, cmd);
    CHECK(!st->odometry_valid);
    fb.counts.seq = 3u;
    fb.counts.left = 2; /* counters restarted */
    fb.counts.right = 2;
    drive_ticks(1, &now, true, cmd);
    CHECK(st->odometry_valid);
    fb.pending[0].kind = OAMR_DRIVE_FAULT_BUS_OFF;
    fb.n_pending = 1u;
    drive_ticks(1, &now, true, cmd);
    CHECK(!st->odometry_valid);
    CHECK(hc.faults == 3u && hc.last_fault == OAMR_DRIVE_FAULT_BUS_OFF);
    CHECK(fabs(st->pose.x_m - 2.0 * 3.141592653589793 * 0.098) < 1e-5); /* no backwards jump */
    drive_ticks(3, &now, true, cmd);
    CHECK(hc.faults == 3u); /* edge, not level */
    CHECK(st->faults_reported == 3u);
}

static void measured_twist_from_feedback(void)
{
    oamr_twist_t cmd = {0.0f, 0.0f};
    uint64_t now = 1000u;
    const oamr_drive_status_t *st;
    setup(true, OAMR_DRIVE_PERMIT_DENIED);
    fb.fb_left = 1.0f;
    fb.fb_right = 3.0f;
    drive_ticks(1, &now, true, cmd);
    st = oamr_drive_control_status(&ctl);
    CHECK(st->measured_valid);
    CHECK(fabsf(st->measured.linear_mps - 0.196f) < 1e-5f);
    CHECK(fabsf(st->measured.angular_rps - 0.49f) < 1e-5f);
    fb.feedback_valid = false;
    drive_ticks(1, &now, true, cmd);
    CHECK(!st->measured_valid && st->measured.linear_mps == 0.0f);
}

static void clock_going_back_restarts_ramp(void)
{
    oamr_twist_t cmd = {0.3f, 0.0f};
    uint64_t now = 1000000u;
    setup(true, OAMR_DRIVE_PERMIT_GRANTED);
    drive_ticks(100, &now, true, cmd);
    CHECK(fb.last_set.left_rad_s > 3.0f);
    now -= 500000u;
    CHECK(oamr_drive_control_tick(&ctl, now) == OAMR_STATUS_OK);
    /* command stamp is in the future for this clock: fresh double says no. */
    CHECK(fb.last_set.left_rad_s == 0.0f);
}

/* ---- RC2-F07 fault validation: cases the F05 mutation check found unguarded ---- */

static bool h_always_fresh(void *ctx, uint64_t command_us, uint64_t now_us)
{
    (void)ctx;
    (void)command_us;
    (void)now_us;
    return true;
}

static void fault_at(oamr_drive_fault_kind_t kind, uint64_t at_us)
{
    fb.pending[0].kind = kind;
    fb.pending[0].at_us = at_us;
    fb.n_pending = 1u;
}

/* Each of the three restart-class faults must, on its own, drop the pose and
 * re-reference the odometry. The older test drove DRIVE_RESTART after the pose
 * was already invalid and never drove BUS_RECOVERED, so neither was proven. */
static void each_restart_class_fault_invalidates_the_pose_and_rebases(void)
{
    static const oamr_drive_fault_kind_t kinds[] = {OAMR_DRIVE_FAULT_DRIVE_RESTART,
                                                    OAMR_DRIVE_FAULT_BUS_RECOVERED,
                                                    OAMR_DRIVE_FAULT_BUS_OFF};
    oamr_twist_t cmd = {0.0f, 0.0f};
    unsigned k;

    for (k = 0u; k < sizeof(kinds) / sizeof(kinds[0]); ++k) {
        uint64_t now = 1000u;
        const oamr_drive_status_t *st;
        double x_before;

        setup(true, OAMR_DRIVE_PERMIT_DENIED);
        fb.counts.valid = true;
        fb.counts.seq = 1u;
        drive_ticks(1, &now, true, cmd); /* reference sample */
        fb.counts.seq = 2u;
        fb.counts.sample_us = now;
        fb.counts.left = 4096;
        fb.counts.right = 4096;
        drive_ticks(1, &now, true, cmd);
        st = oamr_drive_control_status(&ctl);
        CHECK(st->odometry_valid);
        x_before = st->pose.x_m;
        CHECK(x_before > 0.5);

        /* No new count sample on the fault tick: the pose can only drop through the fault. */
        fault_at(kinds[k], now);
        drive_ticks(1, &now, true, cmd);
        CHECK(!st->odometry_valid);
        CHECK(hc.faults == 1u && hc.last_fault == kinds[k]);

        /* The drive restarted its counters: the next sample is a new reference, not a step. */
        fb.counts.seq = 3u;
        fb.counts.sample_us = now;
        fb.counts.left = 2;
        fb.counts.right = 2;
        drive_ticks(1, &now, true, cmd);
        CHECK(st->odometry_valid);
        CHECK(st->odometry_jumps == 0u);
        CHECK(fabs(st->pose.x_m - x_before) < 1e-9);

        fb.counts.seq = 4u;
        fb.counts.sample_us = now;
        fb.counts.left = 2 + 4096;
        fb.counts.right = 2 + 4096;
        drive_ticks(1, &now, true, cmd);
        CHECK(fabs(st->pose.x_m - 2.0 * x_before) < 1e-5);
    }
}

/* On the ZLAC profile a restart-class fault discards a command stamped at or
 * before the fault, even while that command is still inside the freshness window. */
static oamr_drive_backend_ops_t zlac_posed_ops;

static void restart_class_fault_discards_a_command_older_than_the_fault(void)
{
    static const oamr_drive_fault_kind_t kinds[] = {OAMR_DRIVE_FAULT_DRIVE_RESTART,
                                                    OAMR_DRIVE_FAULT_BUS_RECOVERED,
                                                    OAMR_DRIVE_FAULT_BUS_OFF};
    oamr_twist_t cmd = {0.3f, 0.0f};
    unsigned k;
    unsigned later;

    zlac_posed_ops = fake_ops;
    zlac_posed_ops.profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN;
    for (k = 0u; k < sizeof(kinds) / sizeof(kinds[0]); ++k) {
        for (later = 0u; later < 2u; ++later) {
            oamr_drive_control_config_t c = control_cfg();
            oamr_drive_backend_t be = {&zlac_posed_ops, &fb};
            uint64_t now = 1000u;
            const oamr_drive_status_t *st;

            setup(true, OAMR_DRIVE_PERMIT_GRANTED);
            c.configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN;
            CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &c, be, NULL,
                                          &hooks, now) == OAMR_STATUS_OK);
            drive_ticks(50, &now, true, cmd);
            st = oamr_drive_control_status(&ctl);
            CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);

            /* The command was stamped at `now`. later == 0: the fault is at that stamp. later == 1:
             * the fault is one microsecond before it, so the command is newer and must survive. */
            fault_at(kinds[k], later == 0u ? now : now - 1u);
            drive_ticks(1, &now, false, cmd); /* age 20 ms, inside the 100 ms window */
            if (later == 0u) {
                CHECK(st->state == OAMR_DRIVE_STATE_DISABLED);
                CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_COMMAND) != 0u);
                CHECK(fb.last_set.left_rad_s == 0.0f && fb.last_set.right_rad_s == 0.0f);
                /* A new command restarts the ramp from zero. */
                drive_ticks(1, &now, true, cmd);
                CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
                CHECK(fabsf(fb.last_set.left_rad_s - 0.01f / 0.098f) < 1e-4f);
            } else {
                CHECK(st->state == OAMR_DRIVE_STATE_TARGETS_PASSED);
                CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_COMMAND) == 0u);
            }
        }
    }
}

/* A freshness judge that accepts anything must not make "no command yet" usable. */
static void no_command_means_zero_even_when_the_freshness_hook_accepts_anything(void)
{
    oamr_twist_t cmd = {0.3f, 0.0f};
    uint64_t now = 1000u;
    const oamr_drive_status_t *st;

    setup(true, OAMR_DRIVE_PERMIT_GRANTED);
    hooks.command_fresh = h_always_fresh;
    drive_ticks(20, &now, false, cmd);
    st = oamr_drive_control_status(&ctl);
    CHECK((st->inhibit & OAMR_DRIVE_INHIBIT_COMMAND) != 0u);
    CHECK(st->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(fb.nonzero_sets == 0u);
    CHECK(hc.requests == 0u); /* the drive was never asked to enable */
    hooks.command_fresh = h_fresh;
}

/* The older clock test passes even if the step-back is not handled, because its
 * freshness double rejects the future-stamped command by itself. With a judge that
 * accepts the command, only the core's own handling restarts the ramp. */
static void clock_step_back_restarts_the_ramp_when_the_command_is_still_accepted(void)
{
    oamr_twist_t cmd = {0.3f, 0.0f};
    uint64_t now = 1000000u;

    setup(true, OAMR_DRIVE_PERMIT_GRANTED);
    hooks.command_fresh = h_always_fresh;
    drive_ticks(100, &now, true, cmd);
    CHECK(fb.last_set.left_rad_s > 3.0f);
    now -= 500000u;
    CHECK(oamr_drive_control_tick(&ctl, now) == OAMR_STATUS_OK);
    CHECK(fabsf(fb.last_set.left_rad_s) < 1e-6f); /* no step from the wrapped interval */
    drive_ticks(1, &now, false, cmd);
    CHECK(fabsf(fb.last_set.left_rad_s - 0.01f / 0.098f) < 1e-4f); /* ramp restarts from zero */
    hooks.command_fresh = h_fresh;
}

static void init_rejects_incomplete_ops(void)
{
    oamr_drive_backend_ops_t ops = fake_ops;
    oamr_drive_backend_t be = {&ops, &fb};
    oamr_drive_control_config_t c = control_cfg();
    ops.pop_fault = NULL;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL, NULL,
                                  0u) == OAMR_STATUS_INVALID);
    CHECK(oamr_drive_control_tick(&ctl, 1u) == OAMR_STATUS_INVALID);
    be.ops = NULL;
    CHECK(oamr_drive_control_init(&ctl, OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER, &c, be, NULL, NULL,
                                  0u) == OAMR_STATUS_INVALID);
    CHECK(strcmp(oamr_drive_profile_name(OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN), "zltech_canopen") ==
          0);
    CHECK(strcmp(oamr_drive_profile_name((oamr_drive_profile_t)77), "invalid") == 0);
}

int main(void)
{
    RUN(no_provider_means_zero_targets_always);
    RUN(permit_denied_means_zero);
    RUN(permit_value_other_than_granted_is_denied);
    RUN(granted_fresh_and_healthy_passes_limited_targets);
    RUN(stale_command_gives_zero_and_rate_limiter_restarts);
    RUN(missing_command_fresh_hook_means_zero);
    RUN(granted_with_backend_inhibit_is_overridden);
    RUN(profile_mismatch_inhibits_and_reports);
    RUN(bad_limits_or_geometry_inhibit);
    RUN(commands_validated);
    RUN(faults_forwarded_once_and_odometry_rebased);
    RUN(measured_twist_from_feedback);
    RUN(clock_going_back_restarts_ramp);
    RUN(each_restart_class_fault_invalidates_the_pose_and_rebases);
    RUN(restart_class_fault_discards_a_command_older_than_the_fault);
    RUN(no_command_means_zero_even_when_the_freshness_hook_accepts_anything);
    RUN(clock_step_back_restarts_the_ramp_when_the_command_is_still_accepted);
    RUN(init_rejects_incomplete_ops);
    return TEST_END();
}

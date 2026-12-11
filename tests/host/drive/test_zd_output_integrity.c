/* SPDX-License-Identifier: MIT */
/* Option B output-state integrity (RC2-F03, defects B1):
 *   - a failed startup disable must fail the output initialisation;
 *   - the adapter's direction state is only what an apply confirmed;
 *   - break-before-make compares against the confirmed direction;
 *   - a failed apply or disable latches the output as uncertain.
 * A fault-injecting adapter wraps the no-output log adapter. The pin model
 * changes only when an apply or disable call returns true; a call that
 * returns false leaves the model unchanged (worst case: the pins did not
 * move). */
#include "oamr/zd_app.h"
#include "oamr/zd_output.h"

#include "test_harness.h"

#include <string.h>

static oamr_zd_output_log_t lg;
static oamr_zd_output_t out;

typedef struct {
    bool fail_disable;
    bool fail_apply[OAMR_ZD_WHEELS];
    oamr_zd_dir_t pin_dir[OAMR_ZD_WHEELS]; /* what the pins show */
    uint32_t pin_compare[OAMR_ZD_WHEELS];
    uint32_t direct_reversals; /* FWD -> REV or REV -> FWD on a wheel's pins */
    uint32_t apply_calls;
    uint32_t disable_calls;
} fault_adapter_t;

static fault_adapter_t fa;

static bool fa_apply(void *ctx, uint8_t wheel, oamr_zd_dir_t dir, uint32_t compare,
                     uint32_t period, uint64_t now_us)
{
    fault_adapter_t *a = (fault_adapter_t *)ctx;
    oamr_zd_output_ops_t log_ops = oamr_zd_output_log_ops(&lg);
    a->apply_calls += 1u;
    if (wheel >= OAMR_ZD_WHEELS || a->fail_apply[wheel]) {
        return false;
    }
    if ((a->pin_dir[wheel] == OAMR_ZD_DIR_FWD && dir == OAMR_ZD_DIR_REV) ||
        (a->pin_dir[wheel] == OAMR_ZD_DIR_REV && dir == OAMR_ZD_DIR_FWD)) {
        a->direct_reversals += 1u;
    }
    a->pin_dir[wheel] = dir;
    a->pin_compare[wheel] = compare;
    return log_ops.apply(log_ops.ctx, wheel, dir, compare, period, now_us);
}

static bool fa_disable(void *ctx, uint64_t now_us)
{
    fault_adapter_t *a = (fault_adapter_t *)ctx;
    oamr_zd_output_ops_t log_ops = oamr_zd_output_log_ops(&lg);
    a->disable_calls += 1u;
    if (a->fail_disable) {
        return false;
    }
    (void)memset(a->pin_dir, 0, sizeof(a->pin_dir));
    (void)memset(a->pin_compare, 0, sizeof(a->pin_compare));
    return log_ops.disable_all(log_ops.ctx, now_us);
}

static void fa_note(void *ctx, oamr_zd_event_t event, uint32_t detail, uint64_t now_us)
{
    oamr_zd_output_ops_t log_ops = oamr_zd_output_log_ops(&lg);
    (void)ctx;
    log_ops.note(log_ops.ctx, event, detail, now_us);
}

static oamr_zd_output_ops_t fa_ops(void)
{
    oamr_zd_output_ops_t ops;
    ops.apply = fa_apply;
    ops.disable_all = fa_disable;
    ops.note = fa_note;
    ops.ctx = &fa;
    return ops;
}

static void reset_adapter(void)
{
    (void)memset(&fa, 0, sizeof(fa));
    oamr_zd_output_log_init(&lg);
}

/* Init with a healthy adapter, no inversion, enable. */
static void setup_enabled(void)
{
    oamr_zd_output_ops_t ops;
    reset_adapter();
    ops = fa_ops();
    CHECK(oamr_zd_output_init(&out, &ops, 1000u, 1000.0f, false, false, 0u) == OAMR_STATUS_OK);
    oamr_zd_output_enable(&out, true, 1u);
    CHECK(out.enabled);
}

/* (a) Startup disable fails: init must not report OK. */
static void startup_disable_failure_fails_init(void)
{
    oamr_zd_output_ops_t ops;
    reset_adapter();
    fa.fail_disable = true;
    ops = fa_ops();
    CHECK(oamr_zd_output_init(&out, &ops, 1000u, 1000.0f, false, false, 0u) != OAMR_STATUS_OK);
}

/* (a) continued: after a failed startup disable nothing can enable or drive. */
static void startup_disable_failure_never_drives(void)
{
    oamr_zd_output_ops_t ops;
    reset_adapter();
    fa.fail_disable = true;
    ops = fa_ops();
    (void)oamr_zd_output_init(&out, &ops, 1000u, 1000.0f, false, false, 0u);
    fa.fail_disable = false; /* even if the adapter recovers by itself */
    oamr_zd_output_enable(&out, true, 1u);
    CHECK(!out.enabled);
    (void)oamr_zd_output_set(&out, 0u, 500.0f, 2u);
    CHECK(fa.pin_dir[0] == OAMR_ZD_DIR_NONE && fa.pin_compare[0] == 0u);
}

/* (b) After a successful init: forward succeeds, neutral is rejected by the
 * adapter, reverse is then requested. The pins still show FWD, so reverse
 * must never be applied directly. */
static void reversal_after_rejected_neutral(void)
{
    uint8_t w;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        setup_enabled();
        CHECK(oamr_zd_output_set(&out, w, 500.0f, 10u) == OAMR_STATUS_OK);
        CHECK(fa.pin_dir[w] == OAMR_ZD_DIR_FWD);
        fa.fail_apply[w] = true;
        CHECK(oamr_zd_output_set(&out, w, 0.0f, 11u) != OAMR_STATUS_OK);
        fa.fail_apply[w] = false;
        (void)oamr_zd_output_set(&out, w, -500.0f, 12u);
        (void)oamr_zd_output_set(&out, w, -500.0f, 13u);
        CHECK(fa.direct_reversals == 0u);
        CHECK(fa.pin_dir[w] != OAMR_ZD_DIR_REV);
    }
}

/* Drive wheel w to the confirmed direction d (via NONE where needed). */
static void drive_to(uint8_t w, oamr_zd_dir_t d, uint64_t t)
{
    float pwm = (d == OAMR_ZD_DIR_FWD) ? 500.0f : ((d == OAMR_ZD_DIR_REV) ? -500.0f : 0.0f);
    (void)oamr_zd_output_set(&out, w, pwm, t);
    (void)oamr_zd_output_set(&out, w, pwm, t + 1u);
    CHECK(fa.pin_dir[w] == d);
    CHECK(out.confirmed_valid[w] && out.confirmed[w].dir == d);
}

/* After a failure: every later request refused on both wheels, no enable,
 * no pin left driving. */
static void check_latched(void)
{
    uint8_t v;
    CHECK(out.state == OAMR_ZD_OUT_UNCERTAIN);
    CHECK(!out.enabled);
    oamr_zd_output_enable(&out, true, 100u);
    CHECK(!out.enabled);
    for (v = 0u; v < OAMR_ZD_WHEELS; ++v) {
        CHECK(oamr_zd_output_set(&out, v, 700.0f, 101u) == OAMR_STATUS_ERROR);
        CHECK(fa.pin_dir[v] == OAMR_ZD_DIR_NONE && fa.pin_compare[v] == 0u);
    }
    CHECK(fa.direct_reversals == 0u);
}

/* Each transition fails on each wheel, in both wheel orders. */
static void failure_at_every_transition(void)
{
    static const oamr_zd_dir_t from[] = {OAMR_ZD_DIR_NONE, OAMR_ZD_DIR_FWD, OAMR_ZD_DIR_FWD};
    static const float to_pwm[] = {500.0f, 0.0f, -500.0f};
    uint32_t k;
    uint8_t w;
    uint8_t order;
    for (k = 0u; k < 3u; ++k) {
        for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
            for (order = 0u; order < 2u; ++order) {
                uint8_t other = (uint8_t)(1u - w);
                setup_enabled();
                /* Both wheels running; set them up in the chosen order. */
                if (order == 0u) {
                    drive_to(w, from[k], 10u);
                    drive_to(other, OAMR_ZD_DIR_FWD, 12u);
                } else {
                    drive_to(other, OAMR_ZD_DIR_FWD, 10u);
                    drive_to(w, from[k], 12u);
                }
                fa.fail_apply[w] = true;
                CHECK(oamr_zd_output_set(&out, w, to_pwm[k], 20u) == OAMR_STATUS_ERROR);
                CHECK(out.latches == 1u);
                /* The other wheel is inhibited at once (disable confirmed). */
                CHECK(fa.pin_dir[other] == OAMR_ZD_DIR_NONE);
                /* Still failing on that wheel: refused, latched. */
                fa.fail_apply[w] = true;
                fa.fail_disable = true;
                CHECK(oamr_zd_output_rearm(&out, 30u) == OAMR_STATUS_ERROR);
                fa.fail_disable = false;
                fa.fail_apply[w] = false;
                check_latched();
                /* Explicit rearm after a confirmed disable of both wheels. */
                CHECK(oamr_zd_output_rearm(&out, 40u) == OAMR_STATUS_OK);
                CHECK(out.state == OAMR_ZD_OUT_READY && !out.enabled);
                oamr_zd_output_enable(&out, true, 41u);
                CHECK(out.enabled);
                drive_to(w, OAMR_ZD_DIR_REV, 42u);
                CHECK(fa.direct_reversals == 0u);
            }
        }
    }
}

/* A failed disable latches UNCERTAIN; rearm needs a confirmed disable. */
static void failed_disable_latches(void)
{
    setup_enabled();
    drive_to(0u, OAMR_ZD_DIR_FWD, 10u);
    drive_to(1u, OAMR_ZD_DIR_REV, 10u);
    fa.fail_disable = true;
    oamr_zd_output_enable(&out, false, 20u);
    CHECK(out.state == OAMR_ZD_OUT_UNCERTAIN);
    CHECK(!out.confirmed_valid[0] && !out.confirmed_valid[1]);
    oamr_zd_output_disable_all(&out, 21u);
    CHECK(out.state == OAMR_ZD_OUT_UNCERTAIN);
    CHECK(oamr_zd_output_rearm(&out, 22u) == OAMR_STATUS_ERROR);
    fa.fail_disable = false;
    check_latched();
    CHECK(oamr_zd_output_rearm(&out, 23u) == OAMR_STATUS_OK);
    CHECK(out.rearms == 1u);
}

/* No automatic recovery: a disable that succeeds later never clears the
 * latch by itself, and neither does enable(true). */
static void no_automatic_recovery(void)
{
    setup_enabled();
    drive_to(0u, OAMR_ZD_DIR_FWD, 10u);
    fa.fail_apply[0] = true;
    (void)oamr_zd_output_set(&out, 0u, 0.0f, 11u);
    fa.fail_apply[0] = false;
    oamr_zd_output_disable_all(&out, 12u);
    oamr_zd_output_enable(&out, false, 13u);
    oamr_zd_output_enable(&out, true, 14u);
    CHECK(out.state == OAMR_ZD_OUT_UNCERTAIN && !out.enabled);
    CHECK(out.rearms == 0u);
}

/* Requested and confirmed are kept apart. */
static void requested_vs_confirmed(void)
{
    setup_enabled();
    drive_to(1u, OAMR_ZD_DIR_FWD, 10u);
    fa.fail_apply[1] = true;
    fa.fail_disable = true;
    (void)oamr_zd_output_set(&out, 1u, -500.0f, 11u);
    CHECK(out.requested[1].dir == OAMR_ZD_DIR_NONE); /* forced neutral was asked */
    CHECK(!out.confirmed_valid[1]);                  /* nothing confirmed */
    CHECK(fa.pin_dir[1] == OAMR_ZD_DIR_FWD);         /* the worst case is real */
    CHECK(out.state == OAMR_ZD_OUT_UNCERTAIN);
}

/* Rearm from NOT_READY once the startup disable can be confirmed. */
static void rearm_from_not_ready(void)
{
    oamr_zd_output_ops_t ops;
    reset_adapter();
    fa.fail_disable = true;
    ops = fa_ops();
    CHECK(oamr_zd_output_init(&out, &ops, 1000u, 1000.0f, false, false, 0u) ==
          OAMR_STATUS_ERROR);
    CHECK(out.state == OAMR_ZD_OUT_NOT_READY && !oamr_zd_output_ready(&out));
    CHECK(oamr_zd_output_rearm(&out, 1u) == OAMR_STATUS_ERROR);
    fa.fail_disable = false;
    CHECK(oamr_zd_output_rearm(&out, 2u) == OAMR_STATUS_OK);
    CHECK(oamr_zd_output_ready(&out) && !out.enabled);
}

/* (a) at app level: the backend and the app report the failure, the drive
 * core never passes targets and the test provider never gets the outputs
 * enabled, whatever it asks. */
static oamr_zd_app_t app;
static uint32_t fake_raw[2];
static bool fake_counter(void *ctx, uint8_t w, uint32_t *raw)
{
    (void)ctx;
    *raw = fake_raw[w];
    fake_raw[w] += 10u; /* moving wheels: feedback valid */
    return true;
}

static void app_startup_disable_failure(void)
{
    oamr_zd_output_ops_t ops;
    oamr_zd_test_provider_t prov;
    oamr_drive_safety_hooks_t hooks;
    uint64_t t = 1000u;
    uint32_t i;
    reset_adapter();
    fa.fail_disable = true;
    ops = fa_ops();
    (void)memset(&prov, 0, sizeof(prov));
    (void)memset(&hooks, 0, sizeof(hooks));
    prov.app = &app;
    prov.timeout_us = OAMR_ZD_LAB_COMMAND_TIMEOUT_US;
    prov.enable_outputs = true;
    oamr_zd_test_provider_hooks(&prov, &hooks);
    (void)oamr_zd_app_init(&app, fake_counter, NULL, &ops, 1000u, &hooks, t);
    fa.fail_disable = false;
    for (i = 0u; i < 20u; ++i) {
        t += 20000u;
        (void)oamr_zd_app_cmd_vel(&app, 0.2, 0, 0, 0, 0, 0, t);
        (void)oamr_zd_app_tick(&app, t);
        CHECK(!app.backend.out.enabled);
    }
    CHECK(oamr_drive_control_status(&app.ctl)->inhibit != 0u);
    CHECK(oamr_drive_control_status(&app.ctl)->state == OAMR_DRIVE_STATE_DISABLED);
    CHECK(fa.pin_compare[0] == 0u && fa.pin_compare[1] == 0u);
}

int main(void)
{
    RUN(app_startup_disable_failure);
    RUN(failure_at_every_transition);
    RUN(failed_disable_latches);
    RUN(no_automatic_recovery);
    RUN(requested_vs_confirmed);
    RUN(rearm_from_not_ready);
    RUN(startup_disable_failure_fails_init);
    RUN(startup_disable_failure_never_drives);
    RUN(reversal_after_rejected_neutral);
    return TEST_END();
}

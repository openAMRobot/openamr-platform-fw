/* SPDX-License-Identifier: MIT */
/* Option B: output adapter rules and the no-output adapter log. */
#include "oamr/zd_output.h"

#include "test_harness.h"

#include <math.h>
#include <string.h>

static oamr_zd_output_log_t lg;
static oamr_zd_output_t out;
/* Pin model checked on every apply: never FWD and REV active together. */
static uint32_t overlap;
static uint32_t applies;

static void pin_sink(void *ctx, const oamr_zd_log_entry_t *e)
{
    (void)ctx;
    if (e->event == OAMR_ZD_EVT_APPLY) {
        applies += 1u;
        if (e->dir != OAMR_ZD_DIR_NONE && e->dir != OAMR_ZD_DIR_FWD && e->dir != OAMR_ZD_DIR_REV) {
            overlap += 1u;
        }
        if (e->dir == OAMR_ZD_DIR_NONE && e->compare != 0u) {
            overlap += 1u; /* duty without direction */
        }
    }
}

static void setup(void)
{
    oamr_zd_output_ops_t ops;
    oamr_zd_output_log_init(&lg);
    lg.sink = pin_sink;
    overlap = 0u;
    applies = 0u;
    ops = oamr_zd_output_log_ops(&lg);
    CHECK(oamr_zd_output_init(&out, &ops, 1000u, 1023.0f, false, true, 0u) == OAMR_STATUS_OK);
}

static void plan_mapping(void)
{
    oamr_zd_wheel_out_t o = oamr_zd_output_plan(1023.0f, 1023.0f, 1000u, false);
    CHECK(o.dir == OAMR_ZD_DIR_FWD && o.compare == 1000u);
    o = oamr_zd_output_plan(-511.5f, 1023.0f, 1000u, false);
    CHECK(o.dir == OAMR_ZD_DIR_REV && o.compare == 500u);
    o = oamr_zd_output_plan(5000.0f, 1023.0f, 1000u, true);
    CHECK(o.dir == OAMR_ZD_DIR_REV && o.compare == 1000u);
    o = oamr_zd_output_plan(0.5f, 1023.0f, 1000u, false);
    CHECK(o.dir == OAMR_ZD_DIR_NONE && o.compare == 0u);
    o = oamr_zd_output_plan(NAN, 1023.0f, 1000u, false);
    CHECK(o.dir == OAMR_ZD_DIR_NONE && o.compare == 0u);
    o = oamr_zd_output_plan(-INFINITY, 1023.0f, 1000u, false);
    CHECK(o.dir == OAMR_ZD_DIR_NONE && o.compare == 0u);
}

static void boot_logged_and_outputs_disabled(void)
{
    oamr_zd_log_entry_t e;
    setup();
    CHECK(!out.enabled);
    CHECK(lg.by_event[OAMR_ZD_EVT_BOOT] == 1u);
    CHECK(lg.by_event[OAMR_ZD_EVT_DISABLE] == 1u);
    CHECK(oamr_zd_output_set(&out, 0u, 500.0f, 10u) == OAMR_STATUS_OK);
    CHECK(oamr_zd_output_log_get(&lg, 0u, &e));
    CHECK(e.event == OAMR_ZD_EVT_APPLY && e.dir == OAMR_ZD_DIR_NONE && e.compare == 0u);
    CHECK(e.at_us == 10u);
}

static void enabled_request_logged(void)
{
    oamr_zd_log_entry_t e;
    setup();
    oamr_zd_output_enable(&out, true, 5u);
    CHECK(oamr_zd_output_set(&out, 0u, 511.5f, 20u) == OAMR_STATUS_OK);
    CHECK(oamr_zd_output_log_get(&lg, 0u, &e));
    CHECK(e.wheel == 0u && e.dir == OAMR_ZD_DIR_FWD && e.compare == 500u && e.period == 1000u);
    /* Right motor inverted (legacy MOTOR2_INV). */
    CHECK(oamr_zd_output_set(&out, 1u, 511.5f, 20u) == OAMR_STATUS_OK);
    CHECK(lg.state[1].dir == OAMR_ZD_DIR_REV);
    CHECK(oamr_zd_output_set(&out, 2u, 1.0f, 20u) == OAMR_STATUS_INVALID);
}

static void direction_change_breaks_before_make(void)
{
    uint32_t i;
    float seq[] = {400.0f, -400.0f, -400.0f, 400.0f, 400.0f, -1023.0f, 1023.0f, 0.0f, -10.0f};
    setup();
    oamr_zd_output_enable(&out, true, 0u);
    (void)oamr_zd_output_set(&out, 0u, seq[0], 0u);
    CHECK(lg.state[0].dir == OAMR_ZD_DIR_FWD);
    (void)oamr_zd_output_set(&out, 0u, seq[1], 1u);
    CHECK(lg.state[0].dir == OAMR_ZD_DIR_NONE && lg.state[0].compare == 0u);
    (void)oamr_zd_output_set(&out, 0u, seq[2], 2u);
    CHECK(lg.state[0].dir == OAMR_ZD_DIR_REV);
    for (i = 3u; i < sizeof(seq) / sizeof(seq[0]); ++i) {
        oamr_zd_dir_t before = lg.state[0].dir;
        (void)oamr_zd_output_set(&out, 0u, seq[i], i);
        /* Never a direct FWD <-> REV transition. */
        CHECK(!(before == OAMR_ZD_DIR_FWD && lg.state[0].dir == OAMR_ZD_DIR_REV));
        CHECK(!(before == OAMR_ZD_DIR_REV && lg.state[0].dir == OAMR_ZD_DIR_FWD));
    }
    CHECK(out.forced_neutral >= 3u);
    CHECK(overlap == 0u);
}

static void disable_forces_inactive(void)
{
    setup();
    oamr_zd_output_enable(&out, true, 0u);
    (void)oamr_zd_output_set(&out, 0u, 800.0f, 1u);
    (void)oamr_zd_output_set(&out, 1u, 800.0f, 1u);
    oamr_zd_output_enable(&out, false, 2u);
    CHECK(lg.state[0].dir == OAMR_ZD_DIR_NONE && lg.state[1].dir == OAMR_ZD_DIR_NONE);
    CHECK(lg.state[0].compare == 0u && lg.state[1].compare == 0u);
    (void)oamr_zd_output_set(&out, 0u, 800.0f, 3u);
    CHECK(lg.state[0].dir == OAMR_ZD_DIR_NONE);
}

static void ring_wraps_and_counts(void)
{
    uint32_t i;
    oamr_zd_log_entry_t e;
    setup();
    for (i = 0u; i < 3u * OAMR_ZD_LOG_DEPTH; ++i) {
        oamr_zd_output_note(&out, OAMR_ZD_EVT_HOST_UP, i, (uint64_t)i);
    }
    CHECK(lg.total == 3u * OAMR_ZD_LOG_DEPTH + 2u);
    CHECK(oamr_zd_output_log_get(&lg, 0u, &e) && e.compare == 3u * OAMR_ZD_LOG_DEPTH - 1u);
    CHECK(oamr_zd_output_log_get(&lg, OAMR_ZD_LOG_DEPTH - 1u, &e));
    CHECK(!oamr_zd_output_log_get(&lg, OAMR_ZD_LOG_DEPTH, &e));
}

static void bad_init_rejected(void)
{
    oamr_zd_output_ops_t ops = oamr_zd_output_log_ops(&lg);
    CHECK(oamr_zd_output_init(&out, &ops, 0u, 1023.0f, false, false, 0u) == OAMR_STATUS_INVALID);
    ops.apply = NULL;
    CHECK(oamr_zd_output_init(&out, &ops, 10u, 1023.0f, false, false, 0u) ==
          OAMR_STATUS_INVALID);
    CHECK(oamr_zd_output_set(&out, 0u, 1.0f, 0u) == OAMR_STATUS_INVALID);
}

int main(void)
{
    RUN(plan_mapping);
    RUN(boot_logged_and_outputs_disabled);
    RUN(enabled_request_logged);
    RUN(direction_change_breaks_before_make);
    RUN(disable_forces_inactive);
    RUN(ring_wraps_and_counts);
    RUN(bad_init_rejected);
    return TEST_END();
}

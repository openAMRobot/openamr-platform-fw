/* SPDX-License-Identifier: MIT */
/* No-output trace for review (not a pass/fail test): prints every entry of
 * the no-output adapter log through its sink for a short Option B scenario
 * with the test provider: drive forward, an adapter apply failure (latch),
 * the authorised rearm, drive again, then a frozen encoder (ENCODER_SUSPECT).
 * Injected clock; nothing touches hardware. */
#include "oamr/zd_app.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static oamr_zd_app_t app;
static oamr_zd_test_provider_t prov;
static oamr_drive_safety_hooks_t hooks;
static oamr_zd_output_log_t plog; /* pins seen by the fault wrapper */
static double pos[2] = {4000.0, 900.0};
static bool frozen0;
static bool fail_apply1;
static uint64_t now = 1000u;

static const char *const evt[] = {"?", "BOOT", "APPLY", "DISABLE", "HOST_UP", "HOST_DOWN",
                                  "CMD_REJECTED", "CMD_STALE"};
static const char *const dirs[] = {"NONE", "FWD", "REV"};

static void sink(void *ctx, const oamr_zd_log_entry_t *e)
{
    (void)ctx;
    if (e->event == OAMR_ZD_EVT_APPLY) {
        printf("%10llu us  APPLY    wheel=%u dir=%-4s compare=%u/%u\n", (unsigned long long)e->at_us,
               e->wheel, dirs[e->dir < 3u ? e->dir : 0u], e->compare, e->period);
    } else {
        printf("%10llu us  %-8s detail=%u\n", (unsigned long long)e->at_us,
               evt[e->event < 8u ? e->event : 0u], e->compare);
    }
}

static bool rc(void *c, uint8_t w, uint32_t *raw)
{
    int64_t p = (int64_t)floor(pos[w]);
    (void)c;
    *raw = (w == 0u) ? (uint32_t)((uint64_t)(-p) & 0xFFFFu) : (uint32_t)(uint64_t)p;
    return true;
}

static bool fa_apply(void *c, uint8_t w, oamr_zd_dir_t d, uint32_t cm, uint32_t per, uint64_t t)
{
    oamr_zd_output_ops_t l = oamr_zd_output_log_ops(&plog);
    (void)c;
    if (w == 1u && fail_apply1) {
        printf("%10llu us  (adapter refuses apply on wheel 1)\n", (unsigned long long)t);
        return false;
    }
    return l.apply(l.ctx, w, d, cm, per, t);
}

static bool fa_disable(void *c, uint64_t t)
{
    oamr_zd_output_ops_t l = oamr_zd_output_log_ops(&plog);
    (void)c;
    return l.disable_all(l.ctx, t);
}

static void run(uint32_t n, double v)
{
    uint32_t i;
    uint8_t w;
    for (i = 0u; i < n; ++i) {
        now += 20000u;
        for (w = 0u; w < 2u; ++w) {
            const oamr_zd_wheel_out_t *o = &plog.state[w];
            double s = (o->dir == OAMR_ZD_DIR_FWD) ? 1.0 : ((o->dir == OAMR_ZD_DIR_REV) ? -1.0 : 0.0);
            if (w == 1u) {
                s = -s;
            }
            if (!(w == 0u && frozen0)) {
                pos[w] += s * o->compare / 1000.0 * 1023.0 / 9.3 / 60.0 * 1024.0 * 0.02;
            }
        }
        (void)oamr_zd_app_cmd_vel(&app, v, 0, 0, 0, 0, 0, now);
        (void)oamr_zd_app_tick(&app, now);
    }
}

static void state(const char *what)
{
    oamr_zd_readiness_t r;
    oamr_zd_app_readiness(&app, now, &r);
    printf("---- %s: output_state=%d enabled=%d encoders_ready=%d suspect=%u/%u inhibit=0x%x\n",
           what, (int)r.output_state, (int)r.outputs_enabled, (int)r.encoders_ready,
           r.encoder_suspect[0], r.encoder_suspect[1],
           (unsigned)oamr_drive_control_status(&app.ctl)->inhibit);
}

int main(void)
{
    oamr_zd_output_ops_t ops = {fa_apply, fa_disable, NULL, NULL};
    oamr_zd_output_log_init(&plog);
    plog.sink = sink;
    prov.app = &app;
    prov.timeout_us = OAMR_ZD_LAB_COMMAND_TIMEOUT_US;
    prov.enable_outputs = true;
    oamr_zd_test_provider_hooks(&prov, &hooks);
    printf("init status %d\n", (int)oamr_zd_app_init(&app, rc, NULL, &ops, 1000u, &hooks, now));
    oamr_zd_app_set_encoder_source(&app, OAMR_ZD_ENC_SOURCE_FAKE, true);
    run(3u, 0.2);
    state("driving forward");
    fail_apply1 = true;
    run(2u, 0.0);
    fail_apply1 = false;
    run(2u, 0.2);
    state("after apply failure on wheel 1");
    printf("rearm: %d\n", (int)oamr_zd_backend_rearm_outputs(&app.backend, now));
    run(3u, 0.2);
    state("after authorised rearm");
    frozen0 = true;
    run(40u, 0.2);
    state("left encoder frozen 800 ms while driven (dev window 500 ms)");
    printf("log: total=%u both_dirs_seen=%u\n", plog.total, plog.both_dirs_seen);
    return 0;
}

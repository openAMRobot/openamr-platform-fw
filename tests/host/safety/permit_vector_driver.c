/* SPDX-License-Identifier: MIT */
/*
 * Vector driver (platform-fw #84, tests/host/safety/permit_vector_driver.c). Changed for the H723: the pose mask of the cfg line
 * (CONFLICT C8) is still read, because the vectors carry it, but the producer permits STOWED only (OD-6): a vector that asks for any
 * other set of poses makes the driver exit with status 3 instead of passing silently.
 *
 * Integration step 2: the wheel samples, the v / w criterion, the hold and the wheel freshness of the model are NOT in the firmware (it has
 * the one shared base_stopped rule). They are computed here, by the test harness wheel_stop_harness.h, and handed to the permit producer as
 * its stop evidence, so the vectors run unchanged against the producer that is in the firmware.
 *
 * Vector driver for the base permit producer (tests/spec/test_permit_vectors.py).
 *   cfg <v_max> <w_max> <hold_us> <wheel_stale_us> <arm_stale_us> <track_m>
 * <pose_mask> nocfg t <now_us>                       start of a tick boot |
 * session <src> <id> | fault <0|1> | link <0|1> | tick wheel <side> <session>
 * <seq> <valid> <v> arms <session> <seq> <valid> <lpose> <lmov> <lfault>
 * <rpose> <rmov> <rfault> <bimanual> eval                             prints:
 * permit | reason | stop_request | rejections
 */
#include "oamr/base_permit.h"
#include "wheel_stop_harness.h"

#include <stdio.h>
#include <string.h>

#define MAX_REJ 16u

static unsigned rej_n;
static unsigned rej_src[MAX_REJ];
static unsigned rej_why[MAX_REJ];

static void add_rejection(unsigned src, unsigned why)
{
    if (rej_n < MAX_REJ) {
        rej_src[rej_n] = src;
        rej_why[rej_n] = why;
        rej_n++;
    }
}

int main(void)
{
    static oamr_base_permit_t p;
    static wheel_stop_t ws;
    oamr_base_permit_cfg_t cfg = {0};
    wheel_stop_cfg_t wcfg = {0};
    char cmd[16];
    unsigned long long now = 0;

    oamr_base_permit_init(&p, &cfg);
    wheel_stop_init(&ws, NULL);
    while (scanf("%15s", cmd) == 1) {
        if (strcmp(cmd, "cfg") == 0) {
            unsigned mask;
            unsigned hold;
            unsigned stale;
            unsigned arm_stale;

            if (scanf("%f %f %u %u %u %f %u", &wcfg.stop_v_max, &wcfg.stop_w_max, &hold, &stale, &arm_stale, &wcfg.track_m, &mask) != 7) {
                return 2;
            }
            if (mask != (1u << OAMR_POSE_STOWED)) {
                return 3;
            }
            wcfg.stop_hold_us = hold;
            wcfg.wheel_stale_us = stale;
            cfg.arm_stale_us = arm_stale;
            cfg.configured = wheel_stop_configured(&wcfg);
            oamr_base_permit_init(&p, &cfg);
            wheel_stop_init(&ws, &wcfg);
        } else if (strcmp(cmd, "nocfg") == 0) {
            oamr_base_permit_init(&p, NULL);
            wheel_stop_init(&ws, NULL);
        } else if (strcmp(cmd, "t") == 0) {
            if (scanf("%llu", &now) != 1) {
                return 2;
            }
            oamr_base_permit_begin(&p);
            rej_n = 0u;
        } else if (strcmp(cmd, "boot") == 0) {
            oamr_base_permit_boot(&p);
            wheel_stop_boot(&ws);
        } else if (strcmp(cmd, "session") == 0) {
            unsigned src, id;
            if (scanf("%u %u", &src, &id) != 2) {
                return 2;
            }
            if (src < 2u) {
                wheel_stop_session(&ws, src, id);
            } else {
                oamr_base_permit_source_session(&p, OAMR_SRC_ARMS, id);
            }
        } else if (strcmp(cmd, "fault") == 0 || strcmp(cmd, "link") == 0) {
            int v;
            if (scanf("%d", &v) != 1) {
                return 2;
            }
            if (cmd[0] == 'f') {
                oamr_base_permit_base_fault(&p, v != 0);
            } else {
                oamr_base_permit_ctl017_link(&p, v != 0);
            }
        } else if (strcmp(cmd, "tick") == 0) {
        } else if (strcmp(cmd, "wheel") == 0) {
            unsigned side, ses, seq, valid;
            float v;
            int why;
            if (scanf("%u %u %u %u %f", &side, &ses, &seq, &valid, &v) != 5) {
                return 2;
            }
            why = wheel_stop_wheel(&ws, side, ses, seq, valid != 0, v, now);
            if (why >= 0) {
                add_rejection(side, (unsigned)why);
            }
        } else if (strcmp(cmd, "arms") == 0) {
            unsigned ses, seq, valid, lp, lm, lf, rp, rm, rf, bi;
            unsigned before = p.rej_n;
            unsigned i;
            if (scanf("%u %u %u %u %u %u %u %u %u %u", &ses, &seq, &valid, &lp, &lm, &lf, &rp, &rm, &rf,
                      &bi) != 10) {
                return 2;
            }
            oamr_arm_status_t l = {(oamr_pose_t)lp, lm != 0, lf != 0};
            oamr_arm_status_t r = {(oamr_pose_t)rp, rm != 0, rf != 0};
            oamr_base_permit_arms(&p, ses, seq, valid != 0, &l, &r, (oamr_pose_t)bi, now);
            for (i = before; i < p.rej_n; i++) {
                add_rejection(2u, p.rej_why[i]);
            }
        } else if (strcmp(cmd, "eval") == 0) {
            unsigned i;
            static const char *const src[] = {"wheel:left", "wheel:right", "arms:arms"};

            oamr_base_permit_base_stop(&p, wheel_stop_evidence(&ws, now));
            oamr_base_permit_evaluate(&p, now);
            printf("%d | %s | %d |", p.permit, oamr_permit_reason_names[p.reason], p.stop_request);
            for (i = 0; i < rej_n; i++) {
                printf(" %s:%s", src[rej_src[i]], oamr_reject_names[rej_why[i]]);
            }
            printf("\n");
        } else {
            return 2;
        }
    }
    return 0;
}

/* SPDX-License-Identifier: MIT */
/*
 * Vector driver (platform-fw #84, tests/host/safety/permit_vector_driver.c). Changed for the H723: the pose mask of the cfg line
 * (CONFLICT C8) is still read, because the vectors carry it, but the producer permits STOWED only (OD-6): a vector that asks for any
 * other set of poses makes the driver exit with status 3 instead of passing silently.
 *
 * Vector driver for the base permit producer (tests/spec/test_c_vectors.py).
 *   cfg <v_max> <w_max> <hold_us> <wheel_stale_us> <arm_stale_us> <track_m>
 * <pose_mask> nocfg t <now_us>                       start of a tick boot |
 * session <src> <id> | fault <0|1> | link <0|1> | tick wheel <side> <session>
 * <seq> <valid> <v> arms <session> <seq> <valid> <lpose> <lmov> <lfault>
 * <rpose> <rmov> <rfault> <bimanual> eval                             prints:
 * permit | reason | stop_request | rejections
 */
#include "oamr/base_permit.h"

#include <stdio.h>
#include <string.h>

int main(void)
{
    static oamr_base_permit_t p;
    oamr_base_permit_cfg_t cfg = {0};
    char cmd[16];
    unsigned long long now = 0;
    oamr_base_permit_init(&p, &cfg);
    while (scanf("%15s", cmd) == 1) {
        if (strcmp(cmd, "cfg") == 0) {
            unsigned mask;
            if (scanf("%f %f %u %u %u %f %u", &cfg.stop_v_max, &cfg.stop_w_max, &cfg.stop_hold_us,
                      &cfg.wheel_stale_us, &cfg.arm_stale_us, &cfg.track_m, &mask) != 7) {
                return 2;
            }
            if (mask != (1u << OAMR_POSE_STOWED)) {
                return 3;
            }
            cfg.configured = true;
            oamr_base_permit_init(&p, &cfg);
        } else if (strcmp(cmd, "nocfg") == 0) {
            oamr_base_permit_init(&p, NULL);
        } else if (strcmp(cmd, "t") == 0) {
            if (scanf("%llu", &now) != 1) {
                return 2;
            }
            oamr_base_permit_begin(&p);
        } else if (strcmp(cmd, "boot") == 0) {
            oamr_base_permit_boot(&p);
        } else if (strcmp(cmd, "session") == 0) {
            unsigned src, id;
            if (scanf("%u %u", &src, &id) != 2) {
                return 2;
            }
            oamr_base_permit_source_session(&p, (oamr_permit_src_t)src, id);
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
            if (scanf("%u %u %u %u %f", &side, &ses, &seq, &valid, &v) != 5) {
                return 2;
            }
            oamr_base_permit_wheel(&p, (oamr_permit_src_t)side, ses, seq, valid != 0, v, now);
        } else if (strcmp(cmd, "arms") == 0) {
            unsigned ses, seq, valid, lp, lm, lf, rp, rm, rf, bi;
            if (scanf("%u %u %u %u %u %u %u %u %u %u", &ses, &seq, &valid, &lp, &lm, &lf, &rp, &rm, &rf,
                      &bi) != 10) {
                return 2;
            }
            oamr_arm_status_t l = {(oamr_pose_t)lp, lm != 0, lf != 0};
            oamr_arm_status_t r = {(oamr_pose_t)rp, rm != 0, rf != 0};
            oamr_base_permit_arms(&p, ses, seq, valid != 0, &l, &r, (oamr_pose_t)bi, now);
        } else if (strcmp(cmd, "eval") == 0) {
            oamr_base_permit_evaluate(&p, now);
            printf("%d | %s | %d |", p.permit, oamr_permit_reason_names[p.reason], p.stop_request);
            static const char *const src[] = {"wheel:left", "wheel:right", "arms:arms"};
            for (unsigned i = 0; i < p.rej_n; i++) {
                printf(" %s:%s", src[p.rej_src[i]], oamr_reject_names[p.rej_why[i]]);
            }
            printf("\n");
        } else {
            return 2;
        }
    }
    return 0;
}

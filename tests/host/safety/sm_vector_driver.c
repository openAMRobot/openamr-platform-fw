/* SPDX-License-Identifier: MIT */
/*
 * Vector driver for the C safety state machine. Line protocol on stdin, one
 * line per tick, answer on stdout, so tests/spec/test_c_vectors.py can replay
 * every #50 vector against the firmware code with the #50 comparator.
 *   init <c3:0|1>
 *   in <input_name> <0|1>
 *   step <n> {<event> <param> <session_old> <seq_replay> <queued>}*n
 *   cov            (prints fired row IDs, visited states)
 * Step answer: state latches(5) motor lamp charge_request admissible
 *              reasons... | mask... | first | results... | errs
 */
#include "oamr/safety_sm.h"

#include <stdio.h>
#include <string.h>

static const struct {
    const char *name;
    uint16_t bit;
} k_inputs[] = {{"run_ok", OAMR_SM_C_RUN_OK},
                {"base_stopped", OAMR_SM_C_BASE_STOPPED},
                {"arming_ok", OAMR_SM_C_ARMING_OK},
                {"qualified", OAMR_SM_C_QUALIFIED},
                {"charge_pre_ok", OAMR_SM_C_CHARGE_PRE_OK}};

static int event_id(const char *n)
{
    for (int i = 0; i < OAMR_SM_EV_COUNT; i++) {
        if (strcmp(n, oamr_sm_event_names[i]) == 0) {
            return i;
        }
    }
    return -1;
}

int main(void)
{
    static oamr_sm_t sm;
    char cmd[32];
    oamr_sm_init(&sm, NULL);
    while (scanf("%31s", cmd) == 1) {
        if (strcmp(cmd, "init") == 0) {
            int c3 = 0;
            if (scanf("%d", &c3) != 1) {
                return 2;
            }
            oamr_sm_config_t cfg = {c3 != 0};
            oamr_sm_init(&sm, &cfg);
        } else if (strcmp(cmd, "in") == 0) {
            char name[40];
            int v = 0;
            if (scanf("%39s %d", name, &v) != 2) {
                return 2;
            }
            for (size_t i = 0; i < sizeof(k_inputs) / sizeof(k_inputs[0]); i++) {
                if (strcmp(name, k_inputs[i].name) == 0) {
                    oamr_sm_set_input(&sm, k_inputs[i].bit, v != 0);
                }
            }
        } else if (strcmp(cmd, "step") == 0) {
            unsigned n = 0;
            oamr_sm_event_in_t ev[OAMR_SM_MAX_EVENTS];
            if (scanf("%u", &n) != 1 || n > OAMR_SM_MAX_EVENTS) {
                return 2;
            }
            for (unsigned i = 0; i < n; i++) {
                char name[40];
                unsigned p, so, sr, q;
                if (scanf("%39s %u %u %u %u", name, &p, &so, &sr, &q) != 5) {
                    return 2;
                }
                int id = event_id(name);
                ev[i].event = (oamr_sm_event_t)(id < 0 ? 0xFF : id);
                ev[i].param = (uint8_t)p;
                ev[i].session_old = so != 0;
                ev[i].seq_replay = sr != 0;
                ev[i].queued = q != 0;
            }
            uint32_t before = sm.spec_errors;
            oamr_sm_step(&sm, ev, (uint8_t)n);
            printf("%s %u %u %u %u %u %s %d %d %d |", oamr_sm_state_names[sm.state],
                   (sm.cond & OAMR_SM_C_RESET_SEEN) != 0, (sm.cond & OAMR_SM_C_UI_STOP) != 0,
                   (sm.cond & OAMR_SM_C_JETSON_STOP) != 0, (sm.cond & OAMR_SM_C_WCM_LATCHED) != 0,
                   (sm.cond & OAMR_SM_C_INTERLOCK_LATCHED) != 0,
                   sm.motor == OAMR_SM_MOTOR_FOLLOW ? "FOLLOW_CMD" : "ZERO", oamr_sm_lamp_on(&sm),
                   oamr_sm_charge_request(&sm), oamr_sm_motion_admissible(&sm));
            for (unsigned i = 0; i < sm.reasons_n; i++) {
                printf(" %s", oamr_sm_reason_names[sm.reasons[i]]);
            }
            printf(" |");
            for (unsigned i = 0; i < sm.reason_mask_n; i++) {
                printf(" %s", oamr_sm_reason_names[sm.reason_mask[i]]);
            }
            printf(" | %s |", sm.first_reason ? oamr_sm_reason_names[sm.first_reason] : "-");
            for (unsigned i = 0; i < sm.results_n; i++) {
                printf(" %s", sm.results[i] == OAMR_SM_RESULT_ACCEPTED ? "accepted" : "rejected");
            }
            printf(" | %u\n", (unsigned)(sm.spec_errors - before));
        } else if (strcmp(cmd, "cov") == 0) {
            for (unsigned i = 0; i < OAMR_SM_ROW_COUNT; i++) {
                if ((sm.fired >> i) & 1u) {
                    printf(" %s", oamr_sm_rows[i].id);
                }
            }
            printf(" | %u\n", sm.visited);
        } else {
            return 2;
        }
        fflush(stdout);
    }
    return 0;
}

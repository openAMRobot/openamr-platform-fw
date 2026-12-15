/* SPDX-License-Identifier: MIT */
#include "oamr/zd_pwm_encoder_backend.h"

#include <stddef.h>
#include <string.h>

static void count(void *ctx)
{
    if (ctx != NULL) {
        ((oamr_zd_pwm_encoder_backend_t *)ctx)->calls += 1u;
    }
}

static oamr_status_t zd_init(void *ctx, const void *config, uint64_t now_us)
{
    (void)config;
    (void)now_us;
    count(ctx);
    return OAMR_STATUS_ERROR;
}

static oamr_status_t zd_configure(void *ctx, uint64_t now_us)
{
    (void)now_us;
    count(ctx);
    return OAMR_STATUS_ERROR;
}

static oamr_status_t zd_poll(void *ctx, uint64_t now_us)
{
    (void)now_us;
    count(ctx);
    return OAMR_STATUS_ERROR;
}

static oamr_status_t zd_set(void *ctx, const oamr_wheel_speeds_t *wheels, uint64_t now_us)
{
    (void)wheels;
    (void)now_us;
    count(ctx);
    return OAMR_STATUS_ERROR;
}

static oamr_status_t zd_state(void *ctx, uint64_t now_us, oamr_drive_backend_state_t *state)
{
    (void)now_us;
    count(ctx);
    if (state == NULL) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(state, 0, sizeof(*state));
    state->profile = OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER;
    state->inhibit = OAMR_DRIVE_INHIBIT_NOT_IMPLEMENTED;
    state->nmt_state = 0xFFu;
    state->heartbeat_age_us = UINT64_MAX;
    state->left.age_us = UINT64_MAX;
    state->right.age_us = UINT64_MAX;
    return OAMR_STATUS_ERROR;
}

static oamr_status_t zd_counts(void *ctx, oamr_drive_counts_t *counts)
{
    count(ctx);
    if (counts != NULL) {
        (void)memset(counts, 0, sizeof(*counts));
    }
    return OAMR_STATUS_ERROR;
}

static bool zd_pop(void *ctx, oamr_drive_fault_report_t *report)
{
    (void)report;
    count(ctx);
    return false;
}

const oamr_drive_backend_ops_t oamr_zd_pwm_encoder_ops = {
    .profile = OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER,
    .name = "zd_pwm_encoder (not implemented)",
    .init = zd_init,
    .configure = zd_configure,
    .poll = zd_poll,
    .set_wheel_velocities = zd_set,
    .read_state = zd_state,
    .read_odometry_counts = zd_counts,
    .pop_fault = zd_pop,
};

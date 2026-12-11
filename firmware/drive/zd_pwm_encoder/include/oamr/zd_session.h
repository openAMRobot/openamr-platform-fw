/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZD_SESSION_H
#define OAMR_ZD_SESSION_H

/* Portable deliberate-enable/session policy. Board adapters supply physical
 * I/O; this module never calls Arduino, STM32 HAL or a communication stack. */
#include "oamr/zd_app.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OAMR_ZD_SESSION_DISARMED = 0,
    OAMR_ZD_SESSION_WAIT_SEED,
    OAMR_ZD_SESSION_WAIT_FEEDBACK,
    OAMR_ZD_SESSION_ARMED,
} oamr_zd_session_state_t;

typedef struct {
    oamr_zd_session_state_t state;
    uint32_t seed_samples[OAMR_ZD_WHEELS];
    uint32_t enables;
    uint32_t disables;
    uint32_t refused;
} oamr_zd_session_t;

void oamr_zd_session_init(oamr_zd_session_t *session);
void oamr_zd_session_disarm(oamr_zd_session_t *session);
void oamr_zd_session_begin_enable(oamr_zd_session_t *session);

/* Advance after rearm/encoder seeding. Returns ARMED only when the app has
 * real outputs READY, both fresh valid encoder observations, a live host and
 * no backend suspect. The caller must still provide a new fresh command. */
oamr_zd_session_state_t oamr_zd_session_step(oamr_zd_session_t *session,
                                             const oamr_zd_app_t *app, uint64_t now_us);

bool oamr_zd_session_armed(const oamr_zd_session_t *session);

/* Board-instantiable output-enable provider, not the host test provider.
 * app and hooks must outlive the provider and each other. */
typedef struct {
    oamr_zd_app_t *app;
    oamr_zd_session_t session;
    uint32_t enables;
    uint32_t disables;
    uint32_t refused;
    uint32_t faults;
} oamr_zd_output_provider_t;

void oamr_zd_output_provider_init(oamr_zd_output_provider_t *provider, oamr_zd_app_t *app,
                                  oamr_drive_safety_hooks_t *hooks);

/* Deliberate operator action. This only starts rearm/feedback qualification;
 * a fresh command is required afterwards. */
bool oamr_zd_output_provider_request_enable(oamr_zd_output_provider_t *provider,
                                            uint64_t now_us);
void oamr_zd_output_provider_disable(oamr_zd_output_provider_t *provider, uint64_t now_us);
void oamr_zd_output_provider_tick(oamr_zd_output_provider_t *provider, uint64_t now_us);
void oamr_zd_output_provider_host_link(oamr_zd_output_provider_t *provider, bool up,
                                       uint64_t now_us);
bool oamr_zd_output_provider_armed(const oamr_zd_output_provider_t *provider);

#ifdef __cplusplus
}
#endif

#endif

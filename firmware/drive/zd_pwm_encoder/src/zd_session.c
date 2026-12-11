/* SPDX-License-Identifier: MIT */
#include "oamr/zd_session.h"

#include <stddef.h>
#include <string.h>

void oamr_zd_session_init(oamr_zd_session_t *session)
{
    if (session != NULL) {
        (void)memset(session, 0, sizeof(*session));
    }
}

void oamr_zd_session_disarm(oamr_zd_session_t *session)
{
    if (session != NULL) {
        session->state = OAMR_ZD_SESSION_DISARMED;
        ++session->disables;
    }
}

void oamr_zd_session_begin_enable(oamr_zd_session_t *session)
{
    if (session != NULL) {
        session->state = OAMR_ZD_SESSION_WAIT_SEED;
        ++session->enables;
    }
}

oamr_zd_session_state_t oamr_zd_session_step(oamr_zd_session_t *session,
                                             const oamr_zd_app_t *app, uint64_t now_us)
{
    oamr_zd_readiness_t ready;
    if (session == NULL || session->state == OAMR_ZD_SESSION_DISARMED) {
        return OAMR_ZD_SESSION_DISARMED;
    }
    if (app == NULL) {
        session->state = OAMR_ZD_SESSION_DISARMED;
        ++session->refused;
        return session->state;
    }
    oamr_zd_app_readiness(app, now_us, &ready);
    if (!ready.app_init_ok || !ready.encoder_source_ready || !ready.output_real ||
        !app->host_up || ready.output_state != OAMR_ZD_OUT_READY ||
        !oamr_zd_app_host_permitted(app, now_us)) {
        session->state = OAMR_ZD_SESSION_DISARMED;
        ++session->refused;
        return session->state;
    }
    if (session->state == OAMR_ZD_SESSION_WAIT_SEED) {
        uint8_t w;
        bool sampled = true;
        for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
            session->seed_samples[w] = app->backend.quad[w].samples;
            sampled = sampled && session->seed_samples[w] != 0u;
        }
        if (sampled) {
            session->state = OAMR_ZD_SESSION_WAIT_FEEDBACK;
        }
        return session->state;
    }
    for (uint8_t w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        if (app->backend.quad[w].samples == session->seed_samples[w]) {
            return session->state;
        }
    }
    if (ready.encoders_ready) {
        session->state = OAMR_ZD_SESSION_ARMED;
    }
    return session->state;
}

bool oamr_zd_session_armed(const oamr_zd_session_t *session)
{
    return session != NULL && session->state == OAMR_ZD_SESSION_ARMED;
}

/* SPDX-License-Identifier: MIT */
#include "oamr/zd_session.h"

#include <stddef.h>
#include <string.h>

static bool ready(const oamr_zd_output_provider_t *p, uint64_t now_us)
{
    oamr_zd_readiness_t r;
    if (p == NULL || p->app == NULL) {
        return false;
    }
    oamr_zd_app_readiness(p->app, now_us, &r);
    return p->app->host_up && r.app_init_ok && r.encoder_source_ready && r.encoders_ready &&
           r.output_real && r.output_state == OAMR_ZD_OUT_READY &&
           oamr_zd_app_host_permitted(p->app, now_us);
}

static oamr_drive_permit_t permit(void *ctx, const oamr_drive_safety_view_t *view)
{
    oamr_zd_output_provider_t *p = (oamr_zd_output_provider_t *)ctx;
    uint64_t now_us = view != NULL ? view->now_us : 0u;
    bool grant = view != NULL && view->inhibit == 0u &&
                 oamr_zd_session_armed(&p->session) && ready(p, now_us);
    oamr_zd_backend_enable_outputs(&p->app->backend, grant, now_us);
    return grant ? OAMR_DRIVE_PERMIT_GRANTED : OAMR_DRIVE_PERMIT_DENIED;
}

static bool fresh(void *ctx, uint64_t command_us, uint64_t now_us)
{
    oamr_zd_output_provider_t *p = (oamr_zd_output_provider_t *)ctx;
    return p != NULL && p->app != NULL &&
           oamr_zd_command_fresh(p->app->backend_cfg.command_timeout_us, command_us, now_us);
}

static void fault(void *ctx, const oamr_drive_fault_report_t *report)
{
    oamr_zd_output_provider_t *p = (oamr_zd_output_provider_t *)ctx;
    uint64_t now_us = report != NULL ? report->at_us : 0u;
    if (p == NULL || p->app == NULL) {
        return;
    }
    ++p->faults;
    oamr_zd_session_disarm(&p->session);
    /* fix3.4: the command that preceded a fault never drives again. */
    oamr_drive_control_clear_command(&p->app->ctl);
    oamr_zd_backend_enable_outputs(&p->app->backend, false, now_us);
}

void oamr_zd_output_provider_init(oamr_zd_output_provider_t *provider, oamr_zd_app_t *app,
                                  oamr_drive_safety_hooks_t *hooks)
{
    if (provider == NULL || app == NULL || hooks == NULL) {
        return;
    }
    (void)memset(provider, 0, sizeof(*provider));
    provider->app = app;
    oamr_zd_session_init(&provider->session);
    hooks->ctx = provider;
    hooks->permit = permit;
    hooks->command_fresh = fresh;
    hooks->report_fault = fault;
    hooks->request_state = NULL;
}

bool oamr_zd_output_provider_request_enable(oamr_zd_output_provider_t *provider,
                                            uint64_t now_us)
{
    if (provider == NULL || provider->app == NULL || !provider->app->host_up) {
        return false;
    }
    ++provider->enables;
    oamr_drive_control_clear_command(&provider->app->ctl);
    if (oamr_zd_backend_rearm_outputs(&provider->app->backend, now_us) != OAMR_STATUS_OK) {
        ++provider->refused;
        oamr_zd_session_disarm(&provider->session);
        return false;
    }
    if (!oamr_zd_app_reenable(provider->app, now_us)) {
        ++provider->refused;
        oamr_zd_session_disarm(&provider->session);
        return false;
    }
    oamr_zd_session_begin_enable(&provider->session);
    (void)oamr_zd_session_step(&provider->session, provider->app, now_us);
    return true;
}

void oamr_zd_output_provider_disable(oamr_zd_output_provider_t *provider, uint64_t now_us)
{
    if (provider == NULL || provider->app == NULL) {
        return;
    }
    ++provider->disables;
    oamr_zd_session_disarm(&provider->session);
    oamr_drive_control_clear_command(&provider->app->ctl);
    oamr_zd_backend_enable_outputs(&provider->app->backend, false, now_us);
}

void oamr_zd_output_provider_tick(oamr_zd_output_provider_t *provider, uint64_t now_us)
{
    if (provider == NULL || provider->app == NULL) {
        return;
    }
    if (!provider->app->host_up && oamr_zd_session_armed(&provider->session)) {
        oamr_zd_session_disarm(&provider->session);
    }
    (void)oamr_zd_session_step(&provider->session, provider->app, now_us);
}

void oamr_zd_output_provider_host_link(oamr_zd_output_provider_t *provider, bool up,
                                       uint64_t now_us)
{
    if (provider == NULL || provider->app == NULL) {
        return;
    }
    oamr_zd_app_host_link(provider->app, up, now_us);
    if (!up) {
        oamr_zd_session_disarm(&provider->session);
    }
}

bool oamr_zd_output_provider_armed(const oamr_zd_output_provider_t *provider)
{
    return provider != NULL && oamr_zd_session_armed(&provider->session);
}

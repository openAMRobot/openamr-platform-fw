/* SPDX-License-Identifier: MIT */
/*
 * Test-only permit provider for host tests and SIL. NOT the firmware owner's
 * provider (drive_safety_hooks.h); never linked into a board image.
 */
#include "oamr/zd_app.h"

#include <stddef.h>

static oamr_drive_permit_t tp_permit(void *ctx, const oamr_drive_safety_view_t *view)
{
    oamr_zd_test_provider_t *p = (oamr_zd_test_provider_t *)ctx;
    bool grant = view != NULL && view->inhibit == 0u && view->left_feedback_valid &&
                 view->right_feedback_valid &&
                 (!p->use_host_watchdog || oamr_zd_app_host_permitted(p->app, view->now_us));
    p->permit_calls += 1u;
    if (p->enable_outputs && p->app != NULL) {
        oamr_zd_backend_enable_outputs(&p->app->backend, grant, view != NULL ? view->now_us : 0u);
    }
    return grant ? OAMR_DRIVE_PERMIT_GRANTED : OAMR_DRIVE_PERMIT_DENIED;
}

static bool tp_fresh(void *ctx, uint64_t command_us, uint64_t now_us)
{
    oamr_zd_test_provider_t *p = (oamr_zd_test_provider_t *)ctx;
    return oamr_zd_command_fresh(p->timeout_us, command_us, now_us);
}

static void tp_fault(void *ctx, const oamr_drive_fault_report_t *report)
{
    oamr_zd_test_provider_t *p = (oamr_zd_test_provider_t *)ctx;
    (void)report;
    p->faults += 1u;
}

void oamr_zd_test_provider_hooks(oamr_zd_test_provider_t *provider,
                                 oamr_drive_safety_hooks_t *hooks)
{
    if (provider == NULL || hooks == NULL) {
        return;
    }
    hooks->ctx = provider;
    hooks->permit = tp_permit;
    hooks->command_fresh = tp_fresh;
    hooks->report_fault = tp_fault;
    hooks->request_state = NULL;
}

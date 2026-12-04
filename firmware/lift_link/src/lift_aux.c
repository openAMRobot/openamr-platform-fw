/* SPDX-License-Identifier: MIT */
#include "oamr/lift_aux.h"

#define REQUEST_MAX_AGE_US UINT64_C(100000)

static bool active(const oamr_lift_aux_t *aux)
{
    return aux->report.state == OAMR_LIFT_AUX_REQUESTED ||
           aux->report.state == OAMR_LIFT_AUX_SUBMITTED;
}

void oamr_lift_aux_cancel(oamr_lift_aux_t *aux)
{
    aux->cancel_tx = aux->report.submitted_us != 0u;
    if (active(aux)) {
        aux->report.state = OAMR_LIFT_AUX_DROPPED;
    }
}

static void lose_heartbeat(oamr_lift_aux_t *aux)
{
    aux->operational = false;
    aux->report.reported_valid = false;
    oamr_lift_aux_cancel(aux);
}

void oamr_lift_aux_set_bus(oamr_lift_aux_t *aux, bool ready, uint64_t now_us)
{
    if (ready != aux->bus_ready) {
        aux->bus_ready = ready;
        aux->bus_since_us = now_us;
        lose_heartbeat(aux);
    }
}

void oamr_lift_aux_step(oamr_lift_aux_t *aux, uint64_t now_us,
                        oamr_lift_aux_submit_fn submit, void *ctx)
{
    oamr_lift_aux_report_t *report = &aux->report;
    if (aux->operational && now_us - aux->heartbeat_us > aux->heartbeat_max_age_us) {
        lose_heartbeat(aux);
    }
    if (report->reported_valid && now_us - report->reported_us > OAMR_LIFT_AUX_STATUS_MAX_AGE_US) {
        report->reported_valid = false;
    }
    if (report->state == OAMR_LIFT_AUX_SUBMITTED &&
        now_us - report->submitted_us > OAMR_LIFT_AUX_CONFIRM_MAX_AGE_US) {
        report->state = OAMR_LIFT_AUX_UNCONFIRMED;
    }
    if (report->state == OAMR_LIFT_AUX_REQUESTED) {
        if (now_us - report->requested_us > REQUEST_MAX_AGE_US) {
            report->state = OAMR_LIFT_AUX_DROPPED;
        } else if (submit != NULL && submit(&aux->frame, ctx)) {
            aux->cancel_tx = false;
            report->submitted_us = now_us;
            report->state = OAMR_LIFT_AUX_SUBMITTED;
        }
    }
}

bool oamr_lift_aux_request(oamr_lift_aux_t *aux, bool light_on, uint8_t duty,
                           bool getac_enable, uint64_t now_us)
{
    oamr_lift_aux_step(aux, now_us, NULL, NULL);
    if (!aux->bus_ready || !aux->operational || active(aux) ||
        !oamr_lift_encode_aux(light_on, duty, getac_enable, &aux->frame)) {
        return false;
    }
    oamr_lift_aux_report_t *report = &aux->report;
    report->state = OAMR_LIFT_AUX_REQUESTED;
    report->requested_light_on = light_on;
    report->requested_duty = duty;
    report->requested_getac_enable = getac_enable;
    report->requested_us = now_us;
    report->submitted_us = 0u;
    return true;
}

void oamr_lift_aux_observe(oamr_lift_aux_t *aux, const oamr_lift_link_t *link,
                           oamr_lift_rx_t event, uint64_t captured_us)
{
    if (!aux->bus_ready || captured_us < aux->bus_since_us ||
        (aux->operational && captured_us < aux->heartbeat_us)) {
        return;
    }
    if (event == OAMR_LIFT_RX_HEARTBEAT) {
        if (aux->operational && captured_us - aux->heartbeat_us > aux->heartbeat_max_age_us) {
            lose_heartbeat(aux);
        }
        if (link->nmt_state == OAMR_LIFT_NMT_OPERATIONAL) {
            aux->heartbeat_us = captured_us;
            aux->heartbeat_max_age_us = (uint64_t)link->config.heartbeat_timeout_ms * 1000u;
            aux->operational = true;
        } else {
            lose_heartbeat(aux);
        }
        return;
    }
    oamr_lift_aux_report_t *report = &aux->report;
    if (event != OAMR_LIFT_RX_STATUS2 || !aux->operational ||
        captured_us - aux->heartbeat_us > aux->heartbeat_max_age_us ||
        captured_us <= report->reported_us) {
        return;
    }
    report->reported_us = captured_us;
    report->reported_valid = true;
    report->reported_light_on = (link->status2.aux_flags & OAMR_LIFT_AUX_HEAD_LIGHT_ON) != 0u;
    report->reported_getac_enable = (link->status2.aux_flags & OAMR_LIFT_AUX_GETAC_ON) != 0u;

    /* TPDO2 has no request ID, duty echo or physical power-good feedback.
     * This is a timed observation of matching logical flags. */
    if (report->state == OAMR_LIFT_AUX_SUBMITTED && captured_us > report->submitted_us &&
        captured_us - report->submitted_us <= OAMR_LIFT_AUX_CONFIRM_MAX_AGE_US &&
        report->reported_light_on == report->requested_light_on &&
        report->reported_getac_enable == report->requested_getac_enable) {
        report->state = OAMR_LIFT_AUX_LOGICAL_MATCH;
    }
}

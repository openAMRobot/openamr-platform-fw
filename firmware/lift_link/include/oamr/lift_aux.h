/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_AUX_H
#define OAMR_LIFT_AUX_H

#include "oamr/lift_link.h"

#define OAMR_LIFT_AUX_STATUS_MAX_AGE_US UINT64_C(300000)
#define OAMR_LIFT_AUX_CONFIRM_MAX_AGE_US UINT64_C(300000)

typedef enum {
    OAMR_LIFT_AUX_IDLE,
    OAMR_LIFT_AUX_REQUESTED,
    OAMR_LIFT_AUX_SUBMITTED,
    OAMR_LIFT_AUX_LOGICAL_MATCH,
    OAMR_LIFT_AUX_UNCONFIRMED,
    OAMR_LIFT_AUX_DROPPED
} oamr_lift_aux_state_t;

typedef struct {
    oamr_lift_aux_state_t state;
    bool requested_light_on;
    uint8_t requested_duty;
    bool requested_getac_enable;
    uint64_t requested_us;
    uint64_t submitted_us; /* HAL admission, zero until admitted */
    bool reported_valid;
    bool reported_light_on;
    bool reported_getac_enable;
    uint64_t reported_us;
} oamr_lift_aux_report_t;

typedef struct {
    oamr_lift_aux_report_t report;
    oamr_can_frame_t frame;
    uint64_t bus_since_us;
    uint64_t heartbeat_us;
    uint64_t heartbeat_max_age_us;
    bool bus_ready;
    bool operational;
    bool cancel_tx;
} oamr_lift_aux_t;

typedef bool (*oamr_lift_aux_submit_fn)(const oamr_can_frame_t *frame, void *ctx);

/* One pending request, with no default output and no replay after loss. */
void oamr_lift_aux_set_bus(oamr_lift_aux_t *aux, bool ready, uint64_t now_us);
void oamr_lift_aux_observe(oamr_lift_aux_t *aux, const oamr_lift_link_t *link,
                           oamr_lift_rx_t event, uint64_t captured_us);
void oamr_lift_aux_cancel(oamr_lift_aux_t *aux);
bool oamr_lift_aux_request(oamr_lift_aux_t *aux, bool light_on, uint8_t duty,
                           bool getac_enable, uint64_t now_us);
/* A NULL submit callback updates expiry without trying to send. */
void oamr_lift_aux_step(oamr_lift_aux_t *aux, uint64_t now_us,
                        oamr_lift_aux_submit_fn submit, void *ctx);

#endif

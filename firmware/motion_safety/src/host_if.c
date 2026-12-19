/* SPDX-License-Identifier: MIT */
#include "oamr/host_if.h"

#include <stddef.h>
#include <string.h>

bool oamr_host_observer_init(oamr_host_observer_t *obs, const oamr_host_observer_config_t *cfg, const oamr_host_if_t *snapshot)
{
    if (obs == NULL || cfg == NULL || snapshot == NULL || cfg->cmd_timeout_us == 0u || cfg->host_hb_timeout_us == 0u) {
        return false;
    }
    (void)memset(obs, 0, sizeof(*obs));
    obs->cfg = *cfg;
    obs->last_cmd_seq = snapshot->cmd_seq;
    obs->last_hb_seq = snapshot->host_hb_seq;
    obs->last_enable_seq = snapshot->enable_seq;
    obs->last_fault_reset_seq = snapshot->fault_reset_seq;
    obs->initialised = true;
    return true;
}

void oamr_host_observer_update(oamr_host_observer_t *obs, const oamr_host_if_t *snapshot, uint64_t now_us, oamr_host_events_t *events)
{
    oamr_host_events_t none;

    if (events == NULL) {
        events = &none;
    }
    (void)memset(events, 0, sizeof(*events));
    if (obs == NULL || !obs->initialised || snapshot == NULL || now_us == 0u) {
        return;
    }
    if (snapshot->cmd_seq != obs->last_cmd_seq) {
        obs->last_cmd_seq = snapshot->cmd_seq;
        obs->cmd_stamp_us = now_us;
        obs->commands_seen += 1u;
        events->new_command = true;
        events->linear_mps = snapshot->linear_mps;
        events->angular_rps = snapshot->angular_rps;
        events->command_us = now_us;
    }
    if (snapshot->host_hb_seq != obs->last_hb_seq) {
        obs->last_hb_seq = snapshot->host_hb_seq;
        obs->hb_stamp_us = now_us;
        obs->heartbeats_seen += 1u;
        events->new_heartbeat = true;
    }
    if (snapshot->enable_seq != obs->last_enable_seq) {
        obs->last_enable_seq = snapshot->enable_seq;
        obs->enable_requests_seen += 1u;
        events->enable_edge = true;
    }
    if (snapshot->fault_reset_seq != obs->last_fault_reset_seq) {
        obs->last_fault_reset_seq = snapshot->fault_reset_seq;
        obs->fault_reset_requests_seen += 1u;
        events->fault_reset_edge = true;
    }
}

void oamr_host_observer_forget_times(oamr_host_observer_t *obs)
{
    if (obs != NULL) {
        obs->cmd_stamp_us = 0u;
        obs->hb_stamp_us = 0u;
    }
}

bool oamr_host_heartbeat_alive(const oamr_host_observer_t *obs, uint64_t now_us)
{
    return obs != NULL && obs->initialised && obs->hb_stamp_us != 0u && now_us >= obs->hb_stamp_us &&
           now_us - obs->hb_stamp_us <= obs->cfg.host_hb_timeout_us;
}

bool oamr_host_command_fresh(const oamr_host_observer_t *obs, uint64_t command_us, uint64_t now_us)
{
    return obs != NULL && obs->initialised && command_us != 0u && now_us >= command_us &&
           now_us - command_us <= obs->cfg.cmd_timeout_us;
}

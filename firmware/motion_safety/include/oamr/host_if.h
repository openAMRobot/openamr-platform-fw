/* SPDX-License-Identifier: MIT */
#ifndef OAMR_HOST_IF_H
#define OAMR_HOST_IF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The host interface of the base controller: what the micro-ROS adapter (step 2.4) fills in and the motion supervisor reads. A plain struct
 * in RAM: nothing here knows ROS. Six 32-bit words, filled in this order: the payload first, then the counters; a reader that sees a counter
 * change copies the payload and looks at the counter again. The offsets of the first five words are fixed since step 2.4 (0, 4, 8, 12, 16): a new word is
 * appended at the END (fault_reset_seq at 20, 18 Dec) and never inserted.
 *
 *   linear_mps, angular_rps   the body twist of the last /cmd_vel (m/s, rad/s, robot-forward and counter-clockwise positive)
 *   cmd_seq                   changes with every /cmd_vel message (the adapter increments it after the payload)
 *   host_hb_seq               changes with every host heartbeat (the adapter's own periodic counter)
 *   enable_seq                the enable request counter: a CHANGE is a request. It is an edge, not a level: a counter that is held, or
 *                             that was already non-zero at boot, enables nothing.
 *   fault_reset_seq           the fault reset request counter (offset 20): a CHANGE is a request to reset a latched drive fault. Same edge rules as
 *                             enable_seq. It is a separate, deliberate request: an enable request never resets a fault, and a fault reset never enables.
 *
 * Freshness is the LOCAL receipt time: the firmware stamps its own 64-bit clock when it observes a new counter value. A ROS or header
 * timestamp is never used (the clocks of the host and the base are not the same).
 */
typedef struct {
    float linear_mps;
    float angular_rps;
    uint32_t cmd_seq;
    uint32_t host_hb_seq;
    uint32_t enable_seq;
    uint32_t fault_reset_seq;
} oamr_host_if_t;

_Static_assert(sizeof(oamr_host_if_t) == 24u, "the host interface has six 32-bit words; the offsets of the first five are fixed");

typedef struct {
    uint64_t cmd_timeout_us;     /* /cmd_vel stale after this: 200 ms (owner) */
    uint64_t host_hb_timeout_us; /* host heartbeat lost after this: 500 ms (owner) */
} oamr_host_observer_config_t;

typedef struct {
    oamr_host_observer_config_t cfg;
    bool initialised;
    uint32_t last_cmd_seq;
    uint32_t last_hb_seq;
    uint32_t last_enable_seq;
    uint32_t last_fault_reset_seq;
    uint64_t cmd_stamp_us; /* local time of the last new command, 0 = none */
    uint64_t hb_stamp_us;  /* local time of the last new heartbeat, 0 = none */
    uint32_t commands_seen;
    uint32_t heartbeats_seen;
    uint32_t enable_requests_seen;
    uint32_t fault_reset_requests_seen;
} oamr_host_observer_t;

typedef struct {
    bool new_command;
    float linear_mps;
    float angular_rps;
    uint64_t command_us; /* the local stamp of the new command */
    bool new_heartbeat;
    bool enable_edge; /* the enable counter changed since the last update: one request, consumed here */
    bool fault_reset_edge; /* the fault reset counter changed since the last update: one request, consumed here */
} oamr_host_events_t;

/* The counters of the snapshot at start are taken as already seen: a stale value in RAM is no command, no heartbeat and no enable request. */
bool oamr_host_observer_init(oamr_host_observer_t *obs, const oamr_host_observer_config_t *cfg, const oamr_host_if_t *snapshot);

/* One pass: compare the snapshot with what was seen; stamp with now_us (never 0) what is new. */
void oamr_host_observer_update(oamr_host_observer_t *obs, const oamr_host_if_t *snapshot, uint64_t now_us, oamr_host_events_t *events);

/* A heartbeat was seen and the last one is not older than the host heartbeat timeout. A clock that went back is "not alive". */
/* A clock discontinuity (the epoch of the board clock changed): the receipt times kept so far prove nothing. The heartbeat is not alive and no command is fresh until new ones arrive. */
void oamr_host_observer_forget_times(oamr_host_observer_t *obs);
bool oamr_host_heartbeat_alive(const oamr_host_observer_t *obs, uint64_t now_us);

/* The command stamped command_us is not older than the command timeout (command_us = 0 is no command). Same rule everywhere it is asked. */
bool oamr_host_command_fresh(const oamr_host_observer_t *obs, uint64_t command_us, uint64_t now_us);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_HOST_IF_H */

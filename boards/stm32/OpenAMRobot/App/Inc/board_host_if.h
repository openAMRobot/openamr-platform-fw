/* SPDX-License-Identifier: MIT */
#ifndef BOARD_HOST_IF_H
#define BOARD_HOST_IF_H

#include "oamr/host_if.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The host interface of the base controller, in RAM, by symbol: the struct that the micro-ROS adapter (step 2.4) fills in and that the motion
 * supervisor observes (firmware/motion_safety/include/oamr/host_if.h has the layout and the rules: payload first, then the counters; an enable
 * request is a CHANGE of enable_seq; freshness is the local receipt time of a new counter value, never a ROS timestamp).
 *
 * The Renode tests inject commands by writing this symbol through the ELF (nothing in the firmware serves them): linear_mps and angular_rps at
 * offsets 0 and 4, cmd_seq at 8, host_hb_seq at 12, enable_seq at 16 (unchanged since step 2.4) and fault_reset_seq at 20 (appended 18 Dec: the request to reset a
 * latched drive fault; an enable never resets a fault). The struct is 24 bytes.
 */
extern volatile oamr_host_if_t board_host_if;

/* A consistent copy: false when the counters changed while the payload was read (the next pass sees it again). */
bool board_host_if_snapshot(oamr_host_if_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_HOST_IF_H */

/* SPDX-License-Identifier: MIT */
#ifndef BOARD_LOOP_H
#define BOARD_LOOP_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * One pass of the main loop. It runs the checks in this order: the monotonic
 * clock, the stop/RESET inputs, the A/M sense (when due, and its freshness).
 * Each result is reported to the loop gate (oamr_loop_gate), and only as the
 * LAST step of the pass, if every required check ran and passed, is the
 * watchdog refreshed. This is the only place in the program that refreshes
 * the watchdog. A stalled, looping or failing pass therefore lets the IWDG
 * (100 ms) reset the controller.
 */
void board_loop_init(void);
void board_loop_pass(void);

/*
 * The pass without the micro-ROS client: the clock, the inputs, the sense, the drive path, the status messages and the watchdog refresh, as one complete cycle of the loop
 * gate. board_loop_pass() is this followed by board_uros_poll(); the transport of the micro-ROS client calls it while it waits for the agent, so that waiting for a host never
 * stops the Y32 stop, the supervisor or the watchdog refresh. Not for interrupts. Never calls board_uros_poll, so it can be called from inside it.
 */
void board_loop_service(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_LOOP_H */

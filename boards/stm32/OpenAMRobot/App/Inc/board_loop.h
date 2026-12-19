/* SPDX-License-Identifier: MIT */
#ifndef BOARD_LOOP_H
#define BOARD_LOOP_H

#include <stdbool.h>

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

/*
 * True if the clock check of the latest pass passed: the time of that pass may be used to
 * decide something (board_clock_usable: a status of OK or STARTED AND the proof that the
 * TIM13 counter is running). False before the first pass and after any pass in which the
 * check failed, which includes the latched clock failure. Everything that acts on time,
 * or that publishes something derived from it, and that is not already inside the
 * "if (clock_ok)" block of board_loop_pass(), must stop when this is false: a poller
 * added to the loop (the micro-ROS poll of a later phase, status or permit retries) is
 * called from inside that block, or is guarded with
 *
 *     if (board_loop_time_valid()) { ...poll... }
 *
 * so that a failed clock stops it together with the drive, BMS, base and lift polling and
 * the watchdog refresh. The result is that of the last pass and is not updated from an
 * interrupt.
 */
bool board_loop_time_valid(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_LOOP_H */

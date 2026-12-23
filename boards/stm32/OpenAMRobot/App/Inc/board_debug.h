/* SPDX-License-Identifier: MIT */
#ifndef BOARD_DEBUG_H
#define BOARD_DEBUG_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Debug-build hooks. Compiled only when DEBUG is defined (the Debug preset);
 * in Release board_debug_poll() is nothing and board_debug.c is empty, so no
 * hook symbol is in the Release image (a bench step checks this with nm).
 *
 * Stall test: with the Debug image running, set board_debug_stall_request to a
 * non-zero value from the debugger. The next main-loop pass then spins without
 * checking anything or refreshing the watchdog. The IWDG must reset the board
 * within the run period (about 100 ms), and the next boot must log the reset
 * cause as a watchdog reset in board_reset_log.
 *
 * Init time: board_debug_mark_init_start() (right after the watchdog start) and
 * board_debug_mark_init_end() (just before the switch to the run period) record
 * the HAL tick, so board_debug_init_time_ms holds the init time in ms, with 1 ms
 * resolution, for a debugger to read after boot without halting the core. The
 * boot period of the watchdog is set from this measurement.
 */
#ifdef DEBUG
void board_debug_poll(void);
void board_debug_mark_init_start(void);
void board_debug_mark_init_end(void);
#else
#define board_debug_poll() ((void)0)
#define board_debug_mark_init_start() ((void)0)
#define board_debug_mark_init_end() ((void)0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* BOARD_DEBUG_H */

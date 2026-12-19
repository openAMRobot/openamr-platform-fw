/* SPDX-License-Identifier: MIT */
#ifndef BOARD_WATCHDOG_H
#define BOARD_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Independent watchdog (IWDG1), in two periods (oamr_board_config.h has the
 * arithmetic and RM0468 Rev 3 chapter 50 the register sequence):
 *
 *   BOOT  about 500 ms. board_watchdog_start_boot() starts it right after
 *         HAL_Init() and the boot safe output states. Nothing refreshes it
 *         during init, so a hang in the clock, PWR, UART, ADC or FDCAN init
 *         resets the board.
 *   RUN   100 ms. board_watchdog_switch_to_run() rewrites PR and RLR just before
 *         the main loop starts and refreshes once. After that the main loop
 *         refreshes, as the last step of a pass.
 *
 * Both calls use the key sequence of RM0468 section 50.3.3: 0xCCCC starts the
 * counter (start only), 0x5555 opens PR/RLR, PR and RLR are written, the status
 * register must show PVU, RVU and WVU clear (the update takes up to five RC
 * cycles), and 0xAAAA reloads the counter. The wait for the flags is bounded by
 * OAMR_IWDG_UPDATE_WAIT_MAX_MS; on a timeout the call returns false and does not
 * refresh, so the board resets at the end of the period that is running.
 *
 * board_watchdog_configure_debug_halt() sets the debug-halt policy of the counter
 * (independent firmware audit, 19 Dec spot-check, option B): in a Debug build it sets
 * DBGMCU_APB4FZ1.IWDG1 so that the counter stops while a debugger halts the core; in a
 * Release build it explicitly clears that bit (__HAL_DBGMCU_UnFreeze_IWDG1), so that a
 * halted core is reset by the watchdog like a hung one. DBGMCU_APB4FZ1 is not reset by a
 * system reset, which is why the Release build clears it and does not just leave it.
 * Call it before the start.
 *
 * board_watchdog_refresh() reloads the counter and may be called from thread
 * mode only, and only in the RUN period. Called from an interrupt or during
 * init it does nothing, returns false and counts a violation, so no interrupt
 * or init code can keep a stalled board alive.
 */
void board_watchdog_configure_debug_halt(void);
bool board_watchdog_start_boot(void);
bool board_watchdog_switch_to_run(void);
bool board_watchdog_is_started(void);
bool board_watchdog_refresh(void);
uint32_t board_watchdog_refresh_violations(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_WATCHDOG_H */

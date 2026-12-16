/* SPDX-License-Identifier: MIT */
#ifndef BOARD_WATCHDOG_H
#define BOARD_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Independent watchdog (IWDG1). The peripheral is started by the generated
 * MX_IWDG1_Init() from the .ioc values (prescaler 8, reload 399, 100 ms; see
 * oamr_board_config.h for the timeout arithmetic).
 *
 * board_watchdog_freeze_in_debug() sets DBGMCU_APB4FZ1.IWDG1 so the counter
 * stops while a debugger halts the core. Call it before MX_IWDG1_Init().
 *
 * board_watchdog_refresh() reloads the counter and may be called from thread
 * mode only (the main loop). Called from an interrupt it does nothing, returns
 * false and counts a violation, so no interrupt or timer callback can keep a
 * stalled main loop alive.
 */
void board_watchdog_freeze_in_debug(void);
bool board_watchdog_refresh(void);
uint32_t board_watchdog_refresh_violations(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_WATCHDOG_H */

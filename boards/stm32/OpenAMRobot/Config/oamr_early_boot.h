/* SPDX-License-Identifier: MIT */
#ifndef OAMR_EARLY_BOOT_H
#define OAMR_EARLY_BOOT_H

/*
 * Numbers for the code that runs from Reset_Handler before anything is initialised.
 * This header includes only <stdint.h> because system_stm32h7xx.c (built in the vendor
 * object library) includes it; oamr_board_config.h includes it too, so the host tests see it.
 */
#include <stdint.h>

/* ---- Early boot: the regulator-ready wait before main() ----------------- */

/* Reset_Handler calls ExitRun0Mode() (system_stm32h7xx.c) first, before the .data
 * and .bss sections are initialised, before SysTick, before any GPIO is
 * configured and before the IWDG has started. The vendor code enables the LDO
 * and then waits for PWR_CSR1.ACTVOSRDY with no limit: a regulator that never
 * reports ready would hang the core before every other safeguard
 * (independent firmware audit, 18 Dec, finding H4). The wait is now bounded by a
 * poll count (oamr_early_wait_flag, no data and no tick); when the bound is
 * reached the core requests a system reset (SCB->AIRCR.SYSRESETREQ) and no clock
 * configuration is attempted on an unconfirmed supply. A supply that never becomes
 * ready therefore gives a reset loop with one wait per cycle, and nothing but
 * PWR_CR3 has been written. The pins are in their reset state (inputs) throughout;
 * what the external circuit does with them is a hardware item (bench checklist).
 *
 * The core runs from the HSI at reset: 64 MHz (HSIDIV = 1; SystemCoreClock is
 * 64000000 in system_stm32h7xx.c). The bound is a design limit, not a datasheet
 * value: the wait lasts at least OAMR_EARLY_PWR_READY_MIN_WAIT_US. A poll cannot
 * take less than one core cycle, so the count (one poll per cycle) makes the wait
 * at least that long; the real poll is a read over the bus bridges and takes
 * several cycles, so the wait is several times longer. TODO(Evans): confirm the
 * limit against the regulator start-up and VOS-ready times in DS13313 and set it
 * from the bench measurement (bench checklist). */
#define OAMR_RESET_SYSCLK_HZ UINT32_C(64000000)
#define OAMR_EARLY_PWR_READY_MIN_WAIT_US UINT32_C(10000)
#define OAMR_EARLY_POLL_MIN_CYCLES UINT32_C(1)
#define OAMR_EARLY_PWR_READY_MAX_POLLS \
    ((OAMR_EARLY_PWR_READY_MIN_WAIT_US * (OAMR_RESET_SYSCLK_HZ / UINT32_C(1000000))) / OAMR_EARLY_POLL_MIN_CYCLES)

_Static_assert(OAMR_RESET_SYSCLK_HZ % UINT32_C(1000000) == 0u, "the reset clock is a whole number of MHz");
_Static_assert(OAMR_EARLY_PWR_READY_MAX_POLLS > 0u, "the early wait polls at least once");
_Static_assert(OAMR_EARLY_PWR_READY_MIN_WAIT_US <= UINT32_MAX / (OAMR_RESET_SYSCLK_HZ / UINT32_C(1000000)),
               "the poll count fits in 32 bits");

#endif /* OAMR_EARLY_BOOT_H */

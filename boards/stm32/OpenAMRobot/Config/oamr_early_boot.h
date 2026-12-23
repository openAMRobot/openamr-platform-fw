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
 * (independent firmware audit, 18 Dec, finding H4). The wait is bounded by a read count.
 *
 * RAM. RM0468 (Rev 3) section 6.4.1 allows no RAM write in Run* mode until ACTVOSRDY is
 * set, so the function is naked assembly with no stack frame in every build, and
 * tools/ci/check_early_boot.py checks the linked Debug and Release images (independent
 * firmware audit, 19 Dec spot-check).
 *
 * Timeout, 3 attempts and a PARK (owner decision, independent firmware audit 19 Dec round-4 spot-check, answer
 * 13). A wait that times out counts one failed attempt and the core requests a system reset
 * (SCB->AIRCR.SYSRESETREQ); it never goes on to SystemInit or any clock setting. SYSRESETREQ is not a
 * power-on reset (RM0468 section 6.8.4): it cannot repair an invalid supply selection or wiring, so a
 * permanent supply fault must not loop for ever. After OAMR_EARLY_MAX_ATTEMPTS (3) failed waits the next
 * entry PARKS before it touches PWR_CR3: it clears the reset flags (RCC_RSR.RMVF) and sleeps in a WFI loop,
 * with no clock advanced, no pin touched and the IWDG not started. Recovery needs an external supervised
 * reset (NRST) or a power cycle; a parked board does not recover by itself. A transient recovers on the
 * 2nd or 3rd wait and the count is cleared as soon as the supply is ready.
 *
 * The count. RAM cannot be written before ACTVOSRDY, so the count lives in RTC_BKP0R (0x58004050), a
 * backup register that a system reset does not change (RM0468 section 51.7.20). It is written with
 * PWR_CR1.DBP set (the register is write-protected after a reset, RM0468 sections 6.4.4 and 6.8.1; a dummy
 * read of PWR_CR1 follows the write) and its APB clock gate, RCC_APB4ENR.RTCAPBEN, is set at reset
 * (reset value 0x0001 0000, RM0468 section 8.7.47). The stored value is OAMR_EARLY_COUNT_MAGIC | n; any
 * other value is not a count. A count is trusted only if RCC_RSR.SFTRSTF is set, that is if the last reset
 * was the software reset that this code requested: a power-on or pin reset (an operator, a supervisor, a
 * power cycle with VBAT held) starts again at 0 even if the backup register survived. The park clears the
 * flags for that reason (otherwise SFTRSTF would stay set and a pin reset would re-park); after a
 * successful boot main() clears them again (board_boot.c). If the write does not read back, the count
 * cannot bound the loop and the first failed wait parks. None of this is verified on the board (bench items 23 and
 * 24): whether the backup register can be written before ACTVOSRDY, what the reset flags are after a power-on reset
 * with VBAT held, what the board's NRST and pins do while the core parks (bench item 25).
 *
 * The count is a count bound, not a deadline. The core runs from the HSI at reset, nominally
 * 64 MHz (SystemCoreClock is 64000000 in system_stm32h7xx.c); DS13313 (Rev 5) Table 36 gives
 * 63.7 to 64.3 MHz at its reference conditions, with drift over temperature and supply given
 * separately (TODO(Evans): confirm the figures and add the drift). The loop is five
 * instructions (a read of PWR_CSR1 over the bus bridges, a test, a branch, a decrement, a
 * branch): the read alone takes several cycles, but no iteration can take less than one core
 * cycle, so the wait is at least
 *
 *   MAX_READS x 1 cycle / f_max   =   643000 / 64.3 MHz   =   10.0 ms
 *
 * for any clock in the tolerance band. That is the guarantee, and it is a lower bound: the
 * real wait is the product of the real cycles per iteration (bench item 18 measures them) and
 * the real HSI period, several times longer, with no upper bound that this firmware depends
 * on (no watchdog runs yet). The 10 ms is a design limit, not a datasheet value, and not a
 * margin over a measured regulator time: DS13313 gives no maximum for the wait after the
 * PWR_CR3 write (the 550 us of Table 16 is the BOR0-release reset delay). TODO(Evans): set
 * OAMR_EARLY_PWR_READY_MIN_WAIT_US from the bench measurement of the time from the PWR_CR3
 * write to ACTVOSRDY, with margin for supply and temperature.
 *
 * The values are plain integers because system_stm32h7xx.c puts MAX_READS into an assembler
 * instruction. */
#define OAMR_RESET_SYSCLK_NOMINAL_HZ 64000000
#define OAMR_RESET_SYSCLK_MIN_HZ 63700000
#define OAMR_RESET_SYSCLK_MAX_HZ 64300000
#define OAMR_EARLY_PWR_READY_MIN_WAIT_US 10000
#define OAMR_EARLY_POLL_MIN_CYCLES 1
#define OAMR_EARLY_PWR_READY_MAX_READS 643000
/* Failed waits before the park, and the marker that makes a value of RTC_BKP0R a count (the upper half; the lower half
 * is the count). Plain integers: system_stm32h7xx.c puts both into assembler instructions. */
#define OAMR_EARLY_MAX_ATTEMPTS 3
#define OAMR_EARLY_COUNT_MAGIC 0x4F410000
/* The count is the guaranteed minimum wait at the fastest clock and the fastest possible loop. */
_Static_assert(OAMR_EARLY_PWR_READY_MAX_READS ==
                   (OAMR_EARLY_PWR_READY_MIN_WAIT_US * (OAMR_RESET_SYSCLK_MAX_HZ / 1000) / 1000) / OAMR_EARLY_POLL_MIN_CYCLES,
               "the read count is MIN_WAIT x f_max / cycles per read");
_Static_assert(OAMR_RESET_SYSCLK_MIN_HZ < OAMR_RESET_SYSCLK_NOMINAL_HZ && OAMR_RESET_SYSCLK_NOMINAL_HZ < OAMR_RESET_SYSCLK_MAX_HZ,
               "the reset clock band brackets the nominal HSI");
_Static_assert(OAMR_EARLY_PWR_READY_MAX_READS > 0, "the early wait reads at least once");
_Static_assert(OAMR_EARLY_MAX_ATTEMPTS >= 1 && OAMR_EARLY_MAX_ATTEMPTS <= 0xFF, "the attempts fit the count and a cmp immediate");
_Static_assert((OAMR_EARLY_COUNT_MAGIC & 0xFFFF) == 0 && OAMR_EARLY_COUNT_MAGIC != 0, "the marker is the upper half of the register");
_Static_assert(OAMR_EARLY_COUNT_MAGIC < 0x7FFFFFFF, "the marker fits an assembler literal");
_Static_assert(OAMR_EARLY_PWR_READY_MAX_READS < 0x7FFFFFFF, "the read count fits an assembler literal");

#endif /* OAMR_EARLY_BOOT_H */

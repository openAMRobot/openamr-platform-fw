/* SPDX-License-Identifier: MIT */
#ifndef OAMR_EARLY_WAIT_H
#define OAMR_EARLY_WAIT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * A bounded wait for a status flag, for code that runs before anything is
 * initialised: no global or static data, no heap, no tick, no interrupt, no
 * call except the read function. On the STM32H7 it guards the wait for the
 * regulator-ready flag that Reset_Handler makes before the .data and .bss
 * sections are set up, before SysTick, before any GPIO is configured and
 * before the watchdog has started.
 *
 * read returns the status register. The wait polls it until (value & mask)
 * is non-zero (returns true) or it has been read max_polls + 1 times with the
 * flag still clear (returns false). The caller decides what a false return
 * means; it must not go on as if the flag were set. A null read function or a
 * zero mask never succeeds and returns false at once.
 *
 * The time a poll takes is the caller's to bound: see oamr_early_boot.h
 * (OAMR_EARLY_PWR_READY_MAX_POLLS) for how the count is chosen.
 */
typedef uint32_t (*oamr_early_read_fn)(void);

static inline bool oamr_early_wait_flag(oamr_early_read_fn read, uint32_t mask,
                                        uint32_t max_polls)
{
    uint32_t polls = 0u;

    if (read == 0 || mask == 0u) {
        return false;
    }
    for (;;) {
        if ((read() & mask) != 0u) {
            return true;
        }
        if (polls >= max_polls) {
            return false;
        }
        polls++;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* OAMR_EARLY_WAIT_H */

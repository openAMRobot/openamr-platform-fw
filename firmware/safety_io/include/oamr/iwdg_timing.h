/* SPDX-License-Identifier: MIT */
#ifndef OAMR_IWDG_TIMING_H
#define OAMR_IWDG_TIMING_H

#include "oamr/status.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Independent watchdog timing arithmetic, with no register access.
 *
 *   timeout = prescaler_div * (reload + 1) / f_LSI
 *
 * The counter is 12 bits, so reload + 1 is 1..4096. The prescaler divider is
 * one of 4, 8, 16, 32, 64, 128 or 256 (IWDG_PR codes 0..6; code 7 also gives
 * 256). The board passes the LSI frequencies of its datasheet: the nominal
 * value to size the reload and the minimum and maximum to bound the real
 * timeout.
 */
#define OAMR_IWDG_COUNTS_MAX UINT32_C(4096)

/* IWDG_PR code for a divider, or UINT32_MAX if div is not a legal divider. */
uint32_t oamr_iwdg_pr_code(uint32_t div);

/*
 * The smallest legal divider whose 4096 counts reach at least reach_ms at the
 * nominal LSI frequency; 0 if none does. Choosing by reach (not by the
 * smallest divider that fits one timeout) leaves room to lengthen a timeout
 * later without changing the prescaler.
 */
uint32_t oamr_iwdg_pick_div(uint32_t reach_ms, uint32_t lsi_nominal_hz);

/*
 * The reload register value that gives timeout_ms at the nominal LSI
 * frequency with this divider (rounded to the nearest count). OAMR_STATUS_INVALID
 * (and *reload untouched) for a bad divider, a zero argument, or a timeout that
 * needs fewer than 1 or more than 4096 counts.
 */
oamr_status_t oamr_iwdg_reload_for(uint32_t timeout_ms, uint32_t div, uint32_t lsi_nominal_hz,
                                   uint32_t *reload);

/* Timeout in microseconds for a divider and reload at one LSI frequency; 0 for bad input. */
uint32_t oamr_iwdg_timeout_us(uint32_t div, uint32_t reload, uint32_t lsi_hz);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_IWDG_TIMING_H */

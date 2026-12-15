/* SPDX-License-Identifier: MIT */
#ifndef BOARD_BOOT_H
#define BOARD_BOOT_H

#include "oamr/reset_cause.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * First thing in main(), before HAL_Init() and before any peripheral starts.
 *
 * board_boot_capture_reset_cause() reads RCC_RSR once, keeps the decoded cause
 * and clears the flags (RMVF) so the next reset is not mixed with this one.
 *
 * board_boot_safe_outputs() drives every discrete output in
 * OAMR_BOARD_OUTPUT_TABLE to its inactive level, then switches the pin to a
 * push-pull output (level first, driver second, so the pin never drives an
 * active level). It uses only the GPIO clock enable and GPIO registers.
 * Between reset and this call the pins are not driven (analog mode, RM0468
 * section 11.3.1); external hardware must hold the loads inactive for that
 * time.
 */
void board_boot_capture_reset_cause(void);
void board_boot_safe_outputs(void);

/* The record is not valid until board_boot_capture_reset_cause() has run. */
const oamr_reset_record_t *board_boot_reset_record(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_BOOT_H */

/* SPDX-License-Identifier: MIT */
#ifndef APP_SAFETY_H
#define APP_SAFETY_H
/*
 * Board glue of the base safety path (firmware/safety), built only with
 * -DOAMR_SAFETY_BASE=ON (default OFF: the image is PR 1 exactly).
 *
 * LANE H DRAFT. Needs two human approvals, one of them Evans. Not to be
 * flashed on a robot before that approval.
 */
#include "oamr/base_safety.h"
#include "oamr/zlac_backend.h"
#include "oamr/co_frame.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Called by app_drive_init() before oamr_drive_control_init(). Returns the
 * hook table, or NULL (no provider) when motion is not enabled. */
const oamr_drive_safety_hooks_t *app_safety_init(oamr_zlac_backend_t *backend, uint64_t now_us);
/* Frames of the drive bus; true when consumed (answer to a safety write). */
bool app_safety_on_frame(const oamr_co_frame_t *frame, uint64_t now_us);
/* Once per control tick, before oamr_drive_control_tick(). */
void app_safety_tick(uint64_t now_us);
/* Once per control tick, after oamr_drive_control_tick() returned: the only
 * place the hardware watchdog (IWDG1) is fed. */
void app_safety_tick_complete(void);
const oamr_base_safety_t *app_safety_state(void);

/* Board inputs. Weak defaults report every input invalid (unknown denies);
 * fw3-io-a supplies the real reads of Y32 (SAFETY_OK) and RESET NO2 and the
 * CTL-017 lift status. */
void app_safety_read_inputs(oamr_base_safety_inputs_t *in);

#ifdef __cplusplus
}
#endif
#endif /* APP_SAFETY_H */

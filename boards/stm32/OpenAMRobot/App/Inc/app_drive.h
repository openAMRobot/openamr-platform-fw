/* SPDX-License-Identifier: MIT */
#ifndef APP_DRIVE_H
#define APP_DRIVE_H

/*
 * Drive integration point with the App main loop (fw3-io-a owns the loop and
 * calls these through weak defaults; the strong definitions are here).
 *
 *   app_drive_init()  once, after MX_FDCAN*_Init and fdcan_adapter_init().
 *   app_drive_tick()  every main-loop pass; it drains CAN1 every pass and runs
 *                     the control tick every APP_DRIVE_TICK_MS.
 *
 * SAFETY STUB: no permit provider on main. The drive stays disabled until an
 * approved safety PR supplies one. This build sends zero wheel targets only,
 * and with FDCAN1 in bus-monitoring mode (current .ioc) it sends nothing.
 */

#include "oamr/drive_control.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APP_DRIVE_TICK_MS 20U

void app_drive_init(void);
void app_drive_tick(void);

/* Body twist command from the host link (micro-ROS cmd_vel, fw3-io-a). The
 * stamp is taken here. Returns false if rejected. */
bool app_drive_set_command(float linear_mps, float angular_rps);
void app_drive_host_link_lost(void);

/* Drive part of the I8 base status; never NULL after app_drive_init(). */
const oamr_drive_status_t *app_drive_status(void);

typedef struct {
    uint32_t ticks;
    uint32_t tick_overruns;   /* a pass came later than 2 ticks */
    uint32_t max_tick_us;     /* longest control tick measured (DWT) */
    uint32_t frames_received; /* CAN1 frames handed to the backend */
    uint32_t frames_ignored;  /* CAN1 frames not for the drive */
    uint32_t tx_blocked;      /* output refused: not normal mode, bus-off or recovery */
    uint32_t tx_errors;       /* HAL refused the frame, or frame invalid */
} app_drive_counters_t;

const app_drive_counters_t *app_drive_counters(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_DRIVE_H */

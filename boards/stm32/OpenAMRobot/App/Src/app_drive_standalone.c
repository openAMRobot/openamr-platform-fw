/* SPDX-License-Identifier: MIT */
/*
 * Only with OAMR_DRIVE_STANDALONE_LOOP=ON (cmake/oamr_drive_profile.cmake):
 * runs the drive from the main loop of this branch without editing main.c.
 */
#include "app_drive.h"

#include <stdbool.h>
#include <stdint.h>

void __real_fdcan_adapter_poll(uint32_t now_ms);
void __wrap_fdcan_adapter_poll(uint32_t now_ms);

void __wrap_fdcan_adapter_poll(uint32_t now_ms)
{
  static bool started;

  __real_fdcan_adapter_poll(now_ms);
  if (!started)
  {
    app_drive_init();
    started = true;
  }
  app_drive_tick();
}

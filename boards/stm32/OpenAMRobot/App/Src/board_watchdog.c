/* SPDX-License-Identifier: MIT */
#include "board_watchdog.h"

#include "main.h"

extern IWDG_HandleTypeDef hiwdg1;

static volatile uint32_t refresh_violations;

void board_watchdog_freeze_in_debug(void)
{
  __HAL_DBGMCU_FREEZE_IWDG1();
}

bool board_watchdog_refresh(void)
{
  if (__get_IPSR() != 0U)
  {
    refresh_violations++;
    return false;
  }
  return HAL_IWDG_Refresh(&hiwdg1) == HAL_OK;
}

uint32_t board_watchdog_refresh_violations(void)
{
  return refresh_violations;
}

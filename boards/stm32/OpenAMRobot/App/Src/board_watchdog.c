/* SPDX-License-Identifier: MIT */
#include "board_watchdog.h"

#include "main.h"
#include "oamr_board_config.h"

/* IWDG_KR keys, RM0468 Rev 3 section 50.4.2. */
#define BOARD_IWDG_KEY_START UINT32_C(0xCCCC)
#define BOARD_IWDG_KEY_UNLOCK UINT32_C(0x5555)
#define BOARD_IWDG_KEY_RELOAD UINT32_C(0xAAAA)
/* IWDG_SR update flags, RM0468 Rev 3 section 50.4.4. */
#define BOARD_IWDG_SR_UPDATE_FLAGS (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)

typedef enum
{
  WDG_STOPPED = 0,
  WDG_BOOT = 1,
  WDG_RUN = 2
} wdg_state_t;

static volatile wdg_state_t state = WDG_STOPPED;
static volatile uint32_t refresh_violations;

void board_watchdog_configure_debug_halt(void)
{
#ifdef DEBUG
  /* Debug build only: the watchdog stops while a debugger halts the core, so that a breakpoint does not reset the board. */
  __HAL_DBGMCU_FREEZE_IWDG1();
#else
  /* Release: the watchdog keeps counting while a debugger halts the core. The bit survives a system reset, so a
   * freeze left by an earlier debug session is cleared explicitly, not assumed away. */
  __HAL_DBGMCU_UnFreeze_IWDG1();
#endif
}

/* Step 2 to 5 of RM0468 section 50.3.3: unlock, write PR and RLR, wait for the
 * update flags to clear. The wait is bounded by HAL ticks. */
static bool board_watchdog_write_period(uint32_t reload)
{
  const uint32_t t0 = HAL_GetTick();

  IWDG1->KR = BOARD_IWDG_KEY_UNLOCK;
  IWDG1->PR = OAMR_IWDG_PR_CODE;
  IWDG1->RLR = reload;
  while ((IWDG1->SR & BOARD_IWDG_SR_UPDATE_FLAGS) != 0U)
  {
    if ((HAL_GetTick() - t0) > OAMR_IWDG_UPDATE_WAIT_MAX_MS)
    {
      return false;
    }
  }
  return true;
}

bool board_watchdog_start_boot(void)
{
  if (state != WDG_STOPPED)
  {
    return false;
  }
  /* 0xCCCC starts the counter; it cannot be stopped again. It counts from the
   * reset reload (0xFFF at /4, about 0.5 s) until the boot period is written. */
  IWDG1->KR = BOARD_IWDG_KEY_START;
  state = WDG_BOOT;
  if (!board_watchdog_write_period(OAMR_IWDG_BOOT_RELOAD))
  {
    return false;
  }
  /* The start sequence reloads the counter with the boot period. This is the
   * start of the watchdog, not a refresh during init. */
  IWDG1->KR = BOARD_IWDG_KEY_RELOAD;
  return true;
}

bool board_watchdog_switch_to_run(void)
{
  if (state != WDG_BOOT)
  {
    return false;
  }
  if (!board_watchdog_write_period(OAMR_IWDG_RUN_RELOAD))
  {
    /* No refresh: the boot period runs out and resets the board. */
    return false;
  }
  IWDG1->KR = BOARD_IWDG_KEY_RELOAD;
  state = WDG_RUN;
  return true;
}

bool board_watchdog_is_started(void)
{
  return state != WDG_STOPPED;
}

bool board_watchdog_refresh(void)
{
  if (__get_IPSR() != 0U || state != WDG_RUN)
  {
    refresh_violations++;
    return false;
  }
  IWDG1->KR = BOARD_IWDG_KEY_RELOAD;
  return true;
}

uint32_t board_watchdog_refresh_violations(void)
{
  return refresh_violations;
}

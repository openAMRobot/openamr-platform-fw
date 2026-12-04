/* SPDX-License-Identifier: MIT */
#include "app_time.h"
#include "main.h"

uint64_t app_monotonic_us(void)
{
  static uint32_t previous_ms;
  static uint64_t elapsed_ms;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t now_ms = HAL_GetTick();
  elapsed_ms += (uint32_t)(now_ms - previous_ms);
  previous_ms = now_ms;
  uint64_t now_us = elapsed_ms * UINT64_C(1000);
  __set_PRIMASK(primask);
  return now_us != 0U ? now_us : 1U;
}

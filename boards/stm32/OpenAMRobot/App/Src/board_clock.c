/* SPDX-License-Identifier: MIT */
#include "board_clock.h"

#include "main.h"
#include "oamr_board_config.h"

extern TIM_HandleTypeDef htim13;

static oamr_tick_clock_t board_clock;

void board_clock_init(void)
{
  uint64_t first_us = 0U;

  if (!oamr_tick_clock_init_service(&board_clock, OAMR_TIM13_COUNTER_BITS, OAMR_TIM13_TICK_HZ,
                                    OAMR_CLOCK_REFERENCE_TOLERANCE_MS))
  {
    Error_Handler();
  }
  (void)board_clock_now_us(&first_us);
}

oamr_tick_status_t board_clock_now_us(uint64_t *now_us)
{
  oamr_tick_status_t status;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  status = oamr_tick_clock_update(&board_clock, __HAL_TIM_GET_COUNTER(&htim13), HAL_GetTick(), now_us);
  __set_PRIMASK(primask);
  return status;
}

bool board_clock_usable(oamr_tick_status_t status)
{
  return oamr_tick_clock_usable(&board_clock, status);
}

bool board_clock_take_progress(void)
{
  return oamr_tick_clock_take_progress(&board_clock);
}

bool board_clock_failed(void)
{
  return oamr_tick_clock_failed(&board_clock);
}

uint32_t board_clock_epoch(void)
{
  return oamr_tick_clock_epoch(&board_clock);
}

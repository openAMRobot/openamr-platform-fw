/* SPDX-License-Identifier: MIT */
#ifndef BOARD_CLOCK_HAL_H
#define BOARD_CLOCK_HAL_H

/*
 * HAL spellings of the clock choices in oamr_clock_config.h, for
 * SystemClock_Config() in main.c. CubeMX regenerates SystemClock_Config() from
 * the .ioc (default source only), so after a regeneration the lines that use
 * these macros have to be put back (docs/bringup/h723-cubemx-checklist.md).
 * The asserts below stop a build with the other source if HSE_VALUE of the HAL
 * (stm32h7xx_hal_conf.h, also regenerated) or the PLL range code does not match.
 */

#include "main.h"
#include "oamr_clock_config.h"

#if OAMR_HSE_BYPASS == 1
#define OAMR_HAL_HSE_STATE RCC_HSE_BYPASS
#else
#define OAMR_HAL_HSE_STATE RCC_HSE_ON
#endif

#if OAMR_PLL1_VCI_RANGE_CODE == 0
#define OAMR_HAL_PLL1_VCI_RANGE RCC_PLL1VCIRANGE_0
#elif OAMR_PLL1_VCI_RANGE_CODE == 1
#define OAMR_HAL_PLL1_VCI_RANGE RCC_PLL1VCIRANGE_1
#elif OAMR_PLL1_VCI_RANGE_CODE == 2
#define OAMR_HAL_PLL1_VCI_RANGE RCC_PLL1VCIRANGE_2
#else
#define OAMR_HAL_PLL1_VCI_RANGE RCC_PLL1VCIRANGE_3
#endif

_Static_assert(HSE_VALUE == OAMR_HSE_HZ, "HSE_VALUE of the HAL (stm32h7xx_hal_conf.h) is the clock source's frequency");
_Static_assert(RCC_PLL1VCIRANGE_0 == 0x00000000U && RCC_PLL1VCIRANGE_1 == 0x00000004U && RCC_PLL1VCIRANGE_2 == 0x00000008U &&
                   RCC_PLL1VCIRANGE_3 == 0x0000000CU,
               "the PLL1RGE code is the field value shifted to bit 2 (RM0468 section 8.7.11)");

#endif /* BOARD_CLOCK_HAL_H */

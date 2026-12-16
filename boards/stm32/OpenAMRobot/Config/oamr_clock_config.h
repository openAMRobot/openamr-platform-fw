/* SPDX-License-Identifier: MIT */
#ifndef OAMR_CLOCK_CONFIG_H
#define OAMR_CLOCK_CONFIG_H

/*
 * Clock source and PLL1 of the NUCLEO-H723ZG base controller, in one place.
 * Plain C, no HAL include: the firmware, the host tests and the Renode harness
 * all read it. A board or device change edits this file (and
 * boards/stm32/OpenAMRobot only), never a file under firmware/.
 *
 * OAMR_HSE_SOURCE selects where the 192 MHz system clock comes from:
 *
 *   OAMR_HSE_SOURCE_STLINK_MCO_8MHZ  (default, the board as delivered)
 *       8 MHz clock from the MCO output of the on-board ST-LINK, HSE in bypass
 *       mode (UM2407 Rev 6 section 7.5.1: SB45 on, SB44/SB46 off, SB3/SB4 off).
 *       The ST-LINK has to be powered.
 *
 *   OAMR_HSE_SOURCE_X3_25MHZ  (needs a hardware change that is the owner's)
 *       25 MHz crystal X3 on PF0/PH0-PF1/PH1, HSE not in bypass (UM2407 Rev 6
 *       section 7.5.1: X3 25 MHz 6 pF 20 ppm not supplied; SB3 and SB4 on, C69
 *       and C70 fitted with 5.6 pF, SB45 off, SB44 and SB46 off; platform-fw
 *       issue 67).
 *
 * Select the other source with the CMake cache variable OAMR_HSE_SOURCE
 * (boards/stm32/OpenAMRobot/CMakeLists.txt, preset Release-X3), which passes
 * -DOAMR_HSE_SOURCE=OAMR_HSE_SOURCE_<name>. Both options give the same SYSCLK
 * (192 MHz), the same FDCAN kernel clock (PLL1 Q, 48 MHz) and so the same
 * HCLK, PCLK1, TIM13 and ADC clocks; the arithmetic is in the static asserts
 * below and in tests/host/base_io/test_clock_config.c.
 *
 * The .ioc (OpenAMRobot.ioc) holds the default option only. The switch to X3
 * is a CubeMX item (docs/bringup/h723-cubemx-checklist.md).
 */

#include <stdint.h>

#define OAMR_HSE_SOURCE_STLINK_MCO_8MHZ 1
#define OAMR_HSE_SOURCE_X3_25MHZ 2

#ifndef OAMR_HSE_SOURCE
#define OAMR_HSE_SOURCE OAMR_HSE_SOURCE_STLINK_MCO_8MHZ
#endif

/* ---- Per-source numbers --------------------------------------------------- */

#if OAMR_HSE_SOURCE == OAMR_HSE_SOURCE_STLINK_MCO_8MHZ

#define OAMR_HSE_SOURCE_LABEL "STLINK_MCO_8MHZ"
#define OAMR_HSE_HZ UINT32_C(8000000)
#define OAMR_HSE_BYPASS UINT32_C(1)
/* 8 MHz / 2 = 4 MHz at the PLL input (PLL1RGE code 2 = 4 to 8 MHz); VCO 4 MHz x 96 = 384 MHz. */
#define OAMR_PLL1_DIVM UINT32_C(2)
#define OAMR_PLL1_DIVN UINT32_C(96)
#define OAMR_PLL1_VCI_RANGE_CODE UINT32_C(2)

#elif OAMR_HSE_SOURCE == OAMR_HSE_SOURCE_X3_25MHZ

/* 25 MHz crystal, not bypass. A system clock of exactly 192 MHz out of 25 MHz
 * has, in integer mode and inside the PLL limits of RM0468 Rev 3 section 8.7,
 * only solutions with DIVM 25 (the ratio is 384 / 25): DIVM 25, DIVN 384,
 * DIVP 2, DIVQ 8 (VCO 384 MHz), or DIVN 192 with DIVP 1 (VCO 192 MHz, at the
 * bottom edge of the wide range). That puts 1 MHz at the PLL input (PLL1RGE
 * code 0 = 1 to 2 MHz), which RM0468 section 8.7.11 allows but DS13313 Rev 5
 * Table 39 (PLL1, wide VCO range) does not guarantee: its PLL input clock
 * minimum is 2 MHz. The alternative that stays inside the data sheet range
 * needs the fractional divider and is not exact (DIVM 3, DIVN 46, FRACN 655
 * gives 191.99982 MHz, 0.95 ppm low); see docs/hardware/stm32h723/clock-source-x3.md.
 * The choice between the two is TODO(Evans) before the crystal is fitted. The
 * exact integer solution is the default of this option because everything
 * else (CAN, TIM13, ADC) then stays exactly on its design value.
 * OAMR_PLL1_VCI_IN_DS_RANGE below is 0 for it. */
#define OAMR_HSE_SOURCE_LABEL "X3_25MHZ"
#define OAMR_HSE_HZ UINT32_C(25000000)
#define OAMR_HSE_BYPASS UINT32_C(0)
#define OAMR_PLL1_DIVM UINT32_C(25)
#define OAMR_PLL1_DIVN UINT32_C(384)
#define OAMR_PLL1_VCI_RANGE_CODE UINT32_C(0)

#else
#error "OAMR_HSE_SOURCE must be OAMR_HSE_SOURCE_STLINK_MCO_8MHZ or OAMR_HSE_SOURCE_X3_25MHZ"
#endif

/* Same for both sources: pll1_p_ck is SYSCLK, pll1_q_ck the FDCAN kernel clock,
 * pll1_r_ck the trace clock. The fractional divider is not used. */
#define OAMR_PLL1_DIVP UINT32_C(2)
#define OAMR_PLL1_DIVQ UINT32_C(8)
#define OAMR_PLL1_DIVR UINT32_C(2)
#define OAMR_PLL1_FRACN UINT32_C(0)

/* ---- Derived clocks ------------------------------------------------------- */

#define OAMR_PLL1_VCI_HZ (OAMR_HSE_HZ / OAMR_PLL1_DIVM)
#define OAMR_PLL1_VCO_HZ (OAMR_PLL1_VCI_HZ * OAMR_PLL1_DIVN)
#define OAMR_SYSCLK_HZ (OAMR_PLL1_VCO_HZ / OAMR_PLL1_DIVP)
#define OAMR_PLL1_Q_HZ (OAMR_PLL1_VCO_HZ / OAMR_PLL1_DIVQ)
#define OAMR_HCLK_HZ (OAMR_SYSCLK_HZ / UINT32_C(2))  /* D1CPRE /1, HPRE /2 */
#define OAMR_PCLK1_HZ (OAMR_HCLK_HZ / UINT32_C(2))   /* D2PPRE1 /2 */

/* ---- Limits --------------------------------------------------------------- */

/* PLL input clock ranges selected by RCC_PLLCFGR.PLL1RGE (RM0468 Rev 3
 * section 8.7.11, page 381): 0 = 1 to 2 MHz, 1 = 2 to 4, 2 = 4 to 8, 3 = 8 to 16. */
#define OAMR_PLL_VCI_RANGE_MIN_HZ(code) \
    ((code) == 0u ? UINT32_C(1000000) : (code) == 1u ? UINT32_C(2000000) : (code) == 2u ? UINT32_C(4000000) : UINT32_C(8000000))
#define OAMR_PLL_VCI_RANGE_MAX_HZ(code) \
    ((code) == 0u ? UINT32_C(2000000) : (code) == 1u ? UINT32_C(4000000) : (code) == 2u ? UINT32_C(8000000) : UINT32_C(16000000))
/* Wide VCO range (PLL1VCOSEL = 0, the HAL setting RCC_PLL1VCOWIDE): 192 to 836 MHz
 * (RM0468 section 8.7.11; DS13313 Rev 5 Table 39 fVCO_OUT). */
#define OAMR_PLL_VCO_WIDE_MIN_HZ UINT32_C(192000000)
#define OAMR_PLL_VCO_WIDE_MAX_HZ UINT32_C(836000000)
/* DS13313 Rev 5 Table 39 (PLL1, wide VCO range): PLL input clock 2 to 16 MHz;
 * pll1_p_ck up to 300 MHz at voltage scale VOS2, which the board code selects
 * (PWR_REGULATOR_VOLTAGE_SCALE2). */
#define OAMR_PLL_VCI_DS_MIN_HZ UINT32_C(2000000)
#define OAMR_PLL_VCI_DS_MAX_HZ UINT32_C(16000000)
#define OAMR_PLL_P_VOS2_MAX_HZ UINT32_C(300000000)
/* HSE limits, DS13313 Rev 5 Table 31 (external clock, 4 to 50 MHz) and Table 33
 * (crystal, 4 to 50 MHz). */
#define OAMR_HSE_MIN_HZ UINT32_C(4000000)
#define OAMR_HSE_MAX_HZ UINT32_C(50000000)

#define OAMR_PLL1_VCI_IN_RM_RANGE \
    ((OAMR_PLL1_VCI_HZ >= OAMR_PLL_VCI_RANGE_MIN_HZ(OAMR_PLL1_VCI_RANGE_CODE) && \
      OAMR_PLL1_VCI_HZ <= OAMR_PLL_VCI_RANGE_MAX_HZ(OAMR_PLL1_VCI_RANGE_CODE)) ? 1 : 0)
#define OAMR_PLL1_VCI_IN_DS_RANGE \
    ((OAMR_PLL1_VCI_HZ >= OAMR_PLL_VCI_DS_MIN_HZ && OAMR_PLL1_VCI_HZ <= OAMR_PLL_VCI_DS_MAX_HZ) ? 1 : 0)

_Static_assert(OAMR_HSE_HZ >= OAMR_HSE_MIN_HZ && OAMR_HSE_HZ <= OAMR_HSE_MAX_HZ, "HSE frequency is inside the data sheet range");
_Static_assert(OAMR_HSE_BYPASS <= 1u, "HSE bypass is 0 or 1");
_Static_assert(OAMR_PLL1_DIVM >= 1u && OAMR_PLL1_DIVM <= 63u, "DIVM1 is 1 to 63 (RM0468 section 8.7.10)");
_Static_assert(OAMR_PLL1_DIVN >= 4u && OAMR_PLL1_DIVN <= 512u, "DIVN1 is 4 to 512 (RM0468 section 8.7.12)");
_Static_assert(OAMR_PLL1_DIVP == 1u || (OAMR_PLL1_DIVP >= 2u && OAMR_PLL1_DIVP <= 128u && OAMR_PLL1_DIVP % 2u == 0u),
               "DIVP1 is 1 or an even number up to 128 (RM0468 section 8.7.12)");
_Static_assert(OAMR_PLL1_DIVQ >= 1u && OAMR_PLL1_DIVQ <= 128u, "DIVQ1 is 1 to 128");
_Static_assert(OAMR_PLL1_DIVR >= 1u && OAMR_PLL1_DIVR <= 128u, "DIVR1 is 1 to 128");
_Static_assert(OAMR_PLL1_FRACN == 0u, "the fractional divider is not used");
_Static_assert(OAMR_PLL1_VCI_RANGE_CODE <= 3u, "PLL1RGE is a 2-bit code");
_Static_assert(OAMR_HSE_HZ % OAMR_PLL1_DIVM == 0u, "DIVM1 divides the HSE exactly");
_Static_assert(OAMR_PLL1_VCI_IN_RM_RANGE == 1, "the PLL1 input clock is inside the range that PLL1RGE selects (RM0468)");
_Static_assert(OAMR_PLL1_VCO_HZ >= OAMR_PLL_VCO_WIDE_MIN_HZ && OAMR_PLL1_VCO_HZ <= OAMR_PLL_VCO_WIDE_MAX_HZ,
               "the VCO output is inside the wide range of 192 to 836 MHz");
_Static_assert(OAMR_PLL1_VCO_HZ % OAMR_PLL1_DIVP == 0u && OAMR_PLL1_VCO_HZ % OAMR_PLL1_DIVQ == 0u, "the PLL1 outputs divide exactly");
_Static_assert(OAMR_SYSCLK_HZ <= OAMR_PLL_P_VOS2_MAX_HZ, "pll1_p_ck is inside the VOS2 limit");

_Static_assert(OAMR_PLL1_VCO_HZ == UINT32_C(384000000), "PLL1 VCO is 384 MHz");
_Static_assert(OAMR_SYSCLK_HZ == UINT32_C(192000000), "SYSCLK is 192 MHz");
_Static_assert(OAMR_PLL1_Q_HZ == UINT32_C(48000000), "PLL1 Q (FDCAN kernel clock) is 48 MHz");
_Static_assert(OAMR_HCLK_HZ == UINT32_C(96000000), "HCLK is 96 MHz");
_Static_assert(OAMR_PCLK1_HZ == UINT32_C(48000000), "PCLK1 is 48 MHz");

#endif /* OAMR_CLOCK_CONFIG_H */

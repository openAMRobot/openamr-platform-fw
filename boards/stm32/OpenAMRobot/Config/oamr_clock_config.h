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
 *       issue 67). PLL1 uses the fractional divider: DIVM 2, DIVN 30, FRACN 5898.
 *
 * Select the other source with the CMake cache variable OAMR_HSE_SOURCE
 * (boards/stm32/OpenAMRobot/CMakeLists.txt, preset Release-X3), which passes
 * -DOAMR_HSE_SOURCE=OAMR_HSE_SOURCE_<name>.
 *
 * Nominal and actual clocks. OAMR_SYSCLK_HZ, OAMR_PLL1_Q_HZ, OAMR_HCLK_HZ,
 * OAMR_PCLK1_HZ and OAMR_PLL1_VCO_HZ are the design values that both sources
 * aim at (192, 48, 96, 48 and 384 MHz). Every timing parameter (CAN bit
 * rates, TIM13, ADC clock, watchdog) is derived from them, so the two sources
 * share one set of numbers. OAMR_*_ACTUAL_HZ are what the PLL settings
 * of the selected source really produce (integer arithmetic below); they are
 * equal to the design values for the 8 MHz source and 0.96 ppm below them for
 * the 25 MHz source. A static assert holds the VCO within OAMR_CLOCK_MAX_ERROR_PPB
 * of the design value; the bit-rate effect (-0.96 ppm of a CAN bit time) is
 * negligible next to the oscillator tolerance a CAN node needs, and is not compensated.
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
/* 8 MHz / 2 = 4 MHz at the PLL input (PLL1RGE code 2 = 4 to 8 MHz); VCO 4 MHz x 96 = 384 MHz. Integer mode. */
#define OAMR_PLL1_DIVM UINT32_C(2)
#define OAMR_PLL1_DIVN UINT32_C(96)
#define OAMR_PLL1_FRACN UINT32_C(0)
#define OAMR_PLL1_VCI_RANGE_CODE UINT32_C(2)

#elif OAMR_HSE_SOURCE == OAMR_HSE_SOURCE_X3_25MHZ

/* 25 MHz crystal, not bypass. In integer mode and inside the PLL limits of RM0468 Rev 3 section 8.7 an exact
 * 192 MHz out of 25 MHz needs DIVM 25 (the ratio is 384 / 25), a PLL input of 1 MHz, which RM0468 section 8.7.11
 * allows but DS13313 Rev 5 Table 39 (PLL1, wide VCO range, p. 118) does not guarantee: its PLL input clock
 * minimum is 2 MHz (tests/host/base_io/test_clock_config.c searches every integer setting).
 *
 * Decided by the owner: the fractional divider with DIVM 2, DIVN 30, FRACN 5898 (first proposed in platform-fw issue 67
 * as DIVM 5, DIVN 76, FRACN 6554, a 5 MHz input; changed to the 12.5 MHz input below for the lock-time condition).
 *   PLL input   25 MHz / 2 = 12.5 MHz         (RM0468 range code 3 = 8 to 16 MHz; DS13313 2 to 16 MHz)
 *   VCO         12.5 MHz x (30 + 5898 / 8192) = 383 999 633 Hz   (RM0468 section 8.5.5: Fref1_ck x (DIVN1 + FRACN1 / 2^13))
 *   SYSCLK      VCO / 2 = 191 999 816 Hz, -0.96 ppm; PLL1 Q = VCO / 8 = 47 999 954 Hz
 * FRACN 5898 is the integer nearest to the ideal (384 / 12.5 - 30) x 8192 = 5898.24. The HAL writes the fraction in the
 * order of RM0468 section 8.5.5, "PLL initialization phase" (p. 329): PLL1FRACEN cleared, FRACN1 written to
 * RCC_PLL1FRACR (bits 15:3, section 8.7.13), PLL1FRACEN set, then PLL1ON (HAL_RCC_OscConfig,
 * __HAL_RCC_PLLFRACN_DISABLE, _CONFIG, _ENABLE, then __HAL_RCC_PLL_ENABLE).
 *
 * Data sheet condition met: DS13313 Rev 5 Table 39 (p. 118) gives the lock time of the sigma-delta (fractional) mode
 * (25 / 65 / 170 us) for an input clock of 8 MHz or more; the 12.5 MHz input is inside it, and a static assert below holds
 * every fractional setting to it. The cycle-to-cycle jitter is specified for integer mode only (note 4) and the
 * long-term sigma-delta jitter at a 16 MHz input: TODO(Evans) to confirm on the bench. The setting first proposed (5 MHz
 * input) was outside the 8 MHz condition. */
#define OAMR_HSE_SOURCE_LABEL "X3_25MHZ"
#define OAMR_HSE_HZ UINT32_C(25000000)
#define OAMR_HSE_BYPASS UINT32_C(0)
#define OAMR_PLL1_DIVM UINT32_C(2)
#define OAMR_PLL1_DIVN UINT32_C(30)
#define OAMR_PLL1_FRACN UINT32_C(5898)
#define OAMR_PLL1_VCI_RANGE_CODE UINT32_C(3)

#else
#error "OAMR_HSE_SOURCE must be OAMR_HSE_SOURCE_STLINK_MCO_8MHZ or OAMR_HSE_SOURCE_X3_25MHZ"
#endif

/* Same for both sources: pll1_p_ck is SYSCLK, pll1_q_ck the FDCAN kernel clock,
 * pll1_r_ck the trace clock. */
#define OAMR_PLL1_DIVP UINT32_C(2)
#define OAMR_PLL1_DIVQ UINT32_C(8)
#define OAMR_PLL1_DIVR UINT32_C(2)
/* FRACN1 is a 13-bit field (RCC_PLL1FRACR bits 15:3, RM0468 section 8.7.13): the fraction is FRACN / 2^13. */
#define OAMR_PLL1_FRACN_DIVISOR UINT32_C(8192)

/* ---- Nominal clocks: the design values both sources aim at ------------------ */

#define OAMR_PLL1_VCO_HZ UINT32_C(384000000)
#define OAMR_SYSCLK_HZ (OAMR_PLL1_VCO_HZ / OAMR_PLL1_DIVP)
#define OAMR_PLL1_Q_HZ (OAMR_PLL1_VCO_HZ / OAMR_PLL1_DIVQ)
#define OAMR_HCLK_HZ (OAMR_SYSCLK_HZ / UINT32_C(2))  /* D1CPRE /1, HPRE /2 */
#define OAMR_PCLK1_HZ (OAMR_HCLK_HZ / UINT32_C(2))   /* D2PPRE1 /2 */

/* ---- Actual clocks: what the PLL1 settings above produce -------------------- */

#define OAMR_PLL1_VCI_HZ (OAMR_HSE_HZ / OAMR_PLL1_DIVM)
/* VCO = VCI x (DIVN + FRACN / 2^13), truncated to whole hertz; the product VCI x FRACN needs 64 bits. */
#define OAMR_PLL1_VCO_ACTUAL_HZ \
    ((uint32_t)(((uint64_t)OAMR_PLL1_VCI_HZ * OAMR_PLL1_DIVN) + \
                (((uint64_t)OAMR_PLL1_VCI_HZ * OAMR_PLL1_FRACN) / OAMR_PLL1_FRACN_DIVISOR)))
#define OAMR_SYSCLK_ACTUAL_HZ (OAMR_PLL1_VCO_ACTUAL_HZ / OAMR_PLL1_DIVP)
#define OAMR_PLL1_Q_ACTUAL_HZ (OAMR_PLL1_VCO_ACTUAL_HZ / OAMR_PLL1_DIVQ)
#define OAMR_HCLK_ACTUAL_HZ (OAMR_SYSCLK_ACTUAL_HZ / UINT32_C(2))
#define OAMR_PCLK1_ACTUAL_HZ (OAMR_HCLK_ACTUAL_HZ / UINT32_C(2))
/* |actual - nominal| VCO in parts per billion, truncated. */
#define OAMR_PLL1_VCO_ERROR_PPB \
    ((uint32_t)(((uint64_t)(OAMR_PLL1_VCO_ACTUAL_HZ > OAMR_PLL1_VCO_HZ ? OAMR_PLL1_VCO_ACTUAL_HZ - OAMR_PLL1_VCO_HZ \
                                                                       : OAMR_PLL1_VCO_HZ - OAMR_PLL1_VCO_ACTUAL_HZ) * \
                UINT64_C(1000000000)) / OAMR_PLL1_VCO_HZ))
/* The largest error of the actual clocks against the design values that the build accepts: 1 ppm. */
#define OAMR_CLOCK_MAX_ERROR_PPB UINT32_C(1000)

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
/* DS13313 Rev 5 Table 39: the sigma-delta (fractional) mode lock time is specified for a PLL input of 8 MHz or more. */
#define OAMR_PLL_FRAC_VCI_MIN_HZ UINT32_C(8000000)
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
_Static_assert(OAMR_PLL1_FRACN < OAMR_PLL1_FRACN_DIVISOR, "FRACN1 is 13 bits, 0 to 8191 (RM0468 section 8.7.13)");
_Static_assert(OAMR_PLL1_VCI_RANGE_CODE <= 3u, "PLL1RGE is a 2-bit code");
_Static_assert(OAMR_HSE_HZ % OAMR_PLL1_DIVM == 0u, "DIVM1 divides the HSE exactly");
_Static_assert(OAMR_PLL1_VCI_IN_RM_RANGE == 1, "the PLL1 input clock is inside the range that PLL1RGE selects (RM0468)");
_Static_assert(OAMR_PLL1_VCI_IN_DS_RANGE == 1, "the PLL1 input clock is inside DS13313 Rev 5 Table 39 (2 to 16 MHz)");
_Static_assert(OAMR_PLL1_FRACN == 0u || OAMR_PLL1_VCI_HZ >= OAMR_PLL_FRAC_VCI_MIN_HZ,
               "fractional mode needs a PLL input of 8 MHz or more (DS13313 Rev 5 Table 39, sigma-delta lock time)");
_Static_assert(OAMR_PLL1_VCO_ACTUAL_HZ >= OAMR_PLL_VCO_WIDE_MIN_HZ && OAMR_PLL1_VCO_ACTUAL_HZ <= OAMR_PLL_VCO_WIDE_MAX_HZ,
               "the VCO output is inside the wide range of 192 to 836 MHz");
_Static_assert(OAMR_SYSCLK_ACTUAL_HZ <= OAMR_PLL_P_VOS2_MAX_HZ, "pll1_p_ck is inside the VOS2 limit");
_Static_assert(OAMR_PLL1_VCO_ERROR_PPB <= OAMR_CLOCK_MAX_ERROR_PPB, "the actual VCO is within 1 ppm of the design value");
_Static_assert(OAMR_PLL1_FRACN != 0u || OAMR_PLL1_VCO_ACTUAL_HZ == OAMR_PLL1_VCO_HZ, "an integer-mode source hits the design VCO exactly");

_Static_assert(OAMR_PLL1_VCO_HZ == UINT32_C(384000000), "PLL1 VCO is 384 MHz");
_Static_assert(OAMR_SYSCLK_HZ == UINT32_C(192000000), "SYSCLK is 192 MHz");
_Static_assert(OAMR_PLL1_Q_HZ == UINT32_C(48000000), "PLL1 Q (FDCAN kernel clock) is 48 MHz");
_Static_assert(OAMR_HCLK_HZ == UINT32_C(96000000), "HCLK is 96 MHz");
_Static_assert(OAMR_PCLK1_HZ == UINT32_C(48000000), "PCLK1 is 48 MHz");

#endif /* OAMR_CLOCK_CONFIG_H */

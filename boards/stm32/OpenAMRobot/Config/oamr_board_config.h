/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BOARD_CONFIG_H
#define OAMR_BOARD_CONFIG_H

/*
 * Board numbers for the NUCLEO-H723ZG base controller: clock tree, timebase,
 * CAN bit timing and the A/M voltage-sense divider. Plain C, no HAL include,
 * so host tests and the .ioc contract test can read it. A change of board or
 * of one device changes this file (and boards/stm32/OpenAMRobot only), never
 * a file under firmware/.
 *
 * Every value marked TODO(Evans) is a parameter that still needs an owner
 * decision or a measurement; the value given is the default the tests use.
 */

#include <stdint.h>

/* ---- Clock tree: OpenAMRobot.ioc RCC.* and SystemClock_Config() ---------- */

/* HSE is the 8 MHz MCO of the on-board ST-LINK in bypass mode (UM2407 Rev 6
 * section 7.5.1, SB45 on, SB44/SB46/SB3/SB4 off). UM2407 gives no accuracy for
 * that clock and the ST-LINK has to be powered (not the 3V3-only supply, UM2407
 * section 7.4). TODO(Evans): measure the MCO frequency error against the CAN
 * oscillator tolerance before relying on 500/250 kbit/s on a robot. */
#define OAMR_HSE_HZ UINT32_C(8000000)
#define OAMR_PLL1_DIVM UINT32_C(2)
#define OAMR_PLL1_DIVN UINT32_C(96)
#define OAMR_PLL1_DIVP UINT32_C(2)
#define OAMR_PLL1_DIVQ UINT32_C(8)
#define OAMR_PLL1_VCO_HZ ((OAMR_HSE_HZ / OAMR_PLL1_DIVM) * OAMR_PLL1_DIVN)
#define OAMR_SYSCLK_HZ (OAMR_PLL1_VCO_HZ / OAMR_PLL1_DIVP)
#define OAMR_HCLK_HZ (OAMR_SYSCLK_HZ / UINT32_C(2))  /* HPRE /2 */
#define OAMR_PCLK1_HZ (OAMR_HCLK_HZ / UINT32_C(2))   /* D2PPRE1 /2 */

_Static_assert(OAMR_PLL1_VCO_HZ == UINT32_C(384000000), "PLL1 VCO is 384 MHz");
_Static_assert(OAMR_SYSCLK_HZ == UINT32_C(192000000), "SYSCLK is 192 MHz");
_Static_assert(OAMR_HCLK_HZ == UINT32_C(96000000), "HCLK is 96 MHz");
_Static_assert(OAMR_PCLK1_HZ == UINT32_C(48000000), "PCLK1 is 48 MHz");

/* ---- FDCAN bit timing --------------------------------------------------- */

/* The kernel clock is PLL1 Q: HAL_FDCAN_MspInit selects RCC_FDCANCLKSOURCE_PLL
 * and the .ioc shows RCC.FDCANFreq_Value = DIVQ1Freq_Value = 48 MHz. The code
 * does not touch the clock calibration unit: CDIV resets to "divide by 1" and
 * BCC (bypass) is described as the default (RM0468 Rev 3 section 61.7.2, page
 * 2629), so the core's own prescaler makes the time quantum. The register's
 * printed reset value 0x0000 0004 does not show BCC, so TODO(Evans): read
 * FDCAN_CCU_CCFG on the board once and confirm CDIV = 0 and BCC = 1. */
#define OAMR_FDCAN_KERNEL_HZ (OAMR_PLL1_VCO_HZ / OAMR_PLL1_DIVQ)

/* bit rate = kernel / (prescaler * (1 + seg1 + seg2)); the sample point is
 * (1 + seg1) / (1 + seg1 + seg2). */
#define OAMR_FDCAN_BITRATE(prescaler, seg1, seg2) \
    (OAMR_FDCAN_KERNEL_HZ / ((prescaler) * (UINT32_C(1) + (seg1) + (seg2))))
#define OAMR_FDCAN_TQ_PER_BIT(seg1, seg2) (UINT32_C(1) + (seg1) + (seg2))
#define OAMR_FDCAN_SAMPLE_POINT_PERMILLE(seg1, seg2) \
    (((UINT32_C(1) + (seg1)) * UINT32_C(1000)) / OAMR_FDCAN_TQ_PER_BIT(seg1, seg2))

/* FDCAN1: ZLAC8015D traction drive, 500 kbit/s. 48 MHz / 6 = 8 MHz (125 ns),
 * 1 + 13 + 2 = 16 tq = 2 us. */
#define OAMR_FDCAN1_BITRATE_BPS UINT32_C(500000)
#define OAMR_FDCAN1_PRESCALER UINT32_C(6)
#define OAMR_FDCAN1_SEG1 UINT32_C(13)
#define OAMR_FDCAN1_SEG2 UINT32_C(2)
/* FDCAN2: Daly BMS, 250 kbit/s. 48 MHz / 12 = 4 MHz (250 ns), 16 tq = 4 us. */
#define OAMR_FDCAN2_BITRATE_BPS UINT32_C(250000)
#define OAMR_FDCAN2_PRESCALER UINT32_C(12)
#define OAMR_FDCAN2_SEG1 UINT32_C(13)
#define OAMR_FDCAN2_SEG2 UINT32_C(2)
/* FDCAN3: CTL-017 lift node, 500 kbit/s, same timing as FDCAN1. */
#define OAMR_FDCAN3_BITRATE_BPS UINT32_C(500000)
#define OAMR_FDCAN3_PRESCALER UINT32_C(6)
#define OAMR_FDCAN3_SEG1 UINT32_C(13)
#define OAMR_FDCAN3_SEG2 UINT32_C(2)

_Static_assert(OAMR_FDCAN_KERNEL_HZ == UINT32_C(48000000), "FDCAN kernel clock is 48 MHz");
_Static_assert(OAMR_FDCAN_KERNEL_HZ % (OAMR_FDCAN1_PRESCALER * OAMR_FDCAN_TQ_PER_BIT(OAMR_FDCAN1_SEG1, OAMR_FDCAN1_SEG2)) == 0u,
               "FDCAN1 divides the kernel clock exactly");
_Static_assert(OAMR_FDCAN_KERNEL_HZ % (OAMR_FDCAN2_PRESCALER * OAMR_FDCAN_TQ_PER_BIT(OAMR_FDCAN2_SEG1, OAMR_FDCAN2_SEG2)) == 0u,
               "FDCAN2 divides the kernel clock exactly");
_Static_assert(OAMR_FDCAN_KERNEL_HZ % (OAMR_FDCAN3_PRESCALER * OAMR_FDCAN_TQ_PER_BIT(OAMR_FDCAN3_SEG1, OAMR_FDCAN3_SEG2)) == 0u,
               "FDCAN3 divides the kernel clock exactly");
_Static_assert(OAMR_FDCAN_BITRATE(OAMR_FDCAN1_PRESCALER, OAMR_FDCAN1_SEG1, OAMR_FDCAN1_SEG2) == OAMR_FDCAN1_BITRATE_BPS,
               "FDCAN1 timing gives 500 kbit/s");
_Static_assert(OAMR_FDCAN_BITRATE(OAMR_FDCAN2_PRESCALER, OAMR_FDCAN2_SEG1, OAMR_FDCAN2_SEG2) == OAMR_FDCAN2_BITRATE_BPS,
               "FDCAN2 timing gives 250 kbit/s");
_Static_assert(OAMR_FDCAN_BITRATE(OAMR_FDCAN3_PRESCALER, OAMR_FDCAN3_SEG1, OAMR_FDCAN3_SEG2) == OAMR_FDCAN3_BITRATE_BPS,
               "FDCAN3 timing gives 500 kbit/s");

/* ---- TIM13 timebase ----------------------------------------------------- */

/* TIM13 sits on APB1. With TIMPRE = 0 and D2PPRE1 = /2 the timer kernel clock
 * is 2 x PCLK1 = HCLK (RM0468 Rev 3 section 8.5.6, Table 53, page 332). The
 * prescaler 95 therefore gives 96 MHz / 96 = 1 MHz (1 us per count) and the
 * 16-bit counter wraps every 65536 / 1 MHz = 65.536 ms.
 *
 * Why 1 MHz: later carry-overs from the earlier firmware (the MB7060 sensor
 * ages and timeouts) assume a 1 MHz microsecond counter, and at 1 MHz one
 * count is exactly one microsecond, so no scaling is needed. The wrap
 * period doubles (the reference tick must still be read at least once per
 * 65.536 ms; the clock handles a longer gap by the 1 ms HAL tick). The
 * resolution of 1 us is far finer than the 1 ms tick and the 20 ms loop. */
#define OAMR_TIM13_KERNEL_HZ (UINT32_C(2) * OAMR_PCLK1_HZ)
#define OAMR_TIM13_PRESCALER UINT32_C(95)
#define OAMR_TIM13_PERIOD UINT32_C(65535)
#define OAMR_TIM13_TICK_HZ (OAMR_TIM13_KERNEL_HZ / (OAMR_TIM13_PRESCALER + UINT32_C(1)))
#define OAMR_TIM13_COUNTER_BITS UINT8_C(16)

/* Allowed disagreement between the TIM13 count and the 1 ms HAL tick before
 * the clock reports a discontinuity. 2 ms covers the tick being read up to
 * one tick late. TODO(Evans): confirm against the longest interrupt handler. */
#define OAMR_CLOCK_REFERENCE_TOLERANCE_MS UINT32_C(2)

_Static_assert(OAMR_TIM13_KERNEL_HZ == UINT32_C(96000000), "TIM13 kernel clock is 96 MHz");
_Static_assert(OAMR_TIM13_TICK_HZ == UINT32_C(1000000), "TIM13 counts at 1 MHz");
_Static_assert(OAMR_TIM13_PRESCALER <= UINT32_C(65535), "the TIM13 prescaler register is 16 bits");
_Static_assert(OAMR_TIM13_TICK_HZ % UINT32_C(1000) == 0u, "TIM13 rate is a whole number of ticks per ms");
_Static_assert(OAMR_TIM13_PERIOD == (UINT32_C(1) << OAMR_TIM13_COUNTER_BITS) - 1u, "TIM13 runs the full 16 bits");

/* ---- Independent watchdog (IWDG1) ---------------------------------------- */

/* The counter runs from the LSI: 32 kHz typical, 29.4 .. 33.6 kHz over
 * -40..125 C and 1.62..3.6 V (DS13313 Rev 5 Table 38, page 117; the start-up
 * time tsu(LSI) is 80 us typical, 130 us maximum).
 *
 *   timeout = prescaler * (reload + 1) / f_LSI
 *
 * The timeout is 100 ms, the same as the lift node. It is a named parameter
 * (OAMR_IWDG_TIMEOUT_MS); the prescaler and reload follow from it:
 *
 *   prescaler 8  -> one count is 8 / 32 kHz = 250 us
 *   reload    399 -> 400 counts = 100 ms nominal
 *   fastest LSI (33.6 kHz): 3200 / 33.6 kHz = 95.2 ms  (the worst case: the
 *                           loop must refresh inside this)
 *   slowest LSI (29.4 kHz): 3200 / 29.4 kHz = 108.8 ms
 *
 * Prescaler 8 rather than 4 (reload 799 also gives 100 ms): both resolve
 * 100 ms to well under 1 %, but at prescaler 8 the 12-bit reload reaches
 * 4096 x 8 / 32 kHz = 1.024 s, so the timeout can be raised without changing
 * the prescaler. Window mode is off (window = 4095). The option byte IWDG1_HW
 * must be 0 (software mode) so the watchdog starts only in MX_IWDG1_Init().
 *
 * TODO(Evans): raise OAMR_IWDG_TIMEOUT_MS only if the bench shows that the
 * micro-ROS agent link or a blocking serial transfer legitimately holds the
 * main loop longer than OAMR_MAIN_LOOP_STALL_BUDGET_MS; do not raise it to
 * make a stall disappear without finding the stall. */
#define OAMR_LSI_NOMINAL_HZ UINT32_C(32000)
#define OAMR_LSI_MIN_HZ UINT32_C(29400)
#define OAMR_LSI_MAX_HZ UINT32_C(33600)
#define OAMR_IWDG_TIMEOUT_MS UINT32_C(100)
#define OAMR_IWDG_PRESCALER_DIV UINT32_C(8)
#define OAMR_IWDG_RELOAD \
    ((OAMR_IWDG_TIMEOUT_MS * OAMR_LSI_NOMINAL_HZ) / (OAMR_IWDG_PRESCALER_DIV * UINT32_C(1000)) - UINT32_C(1))
#define OAMR_IWDG_TIMEOUT_NOMINAL_MS \
    ((OAMR_IWDG_PRESCALER_DIV * (OAMR_IWDG_RELOAD + UINT32_C(1)) * UINT32_C(1000)) / OAMR_LSI_NOMINAL_HZ)
/* Shortest timeout (fastest LSI) and longest (slowest LSI). */
#define OAMR_IWDG_TIMEOUT_MIN_MS \
    ((OAMR_IWDG_PRESCALER_DIV * (OAMR_IWDG_RELOAD + UINT32_C(1)) * UINT32_C(1000)) / OAMR_LSI_MAX_HZ)
#define OAMR_IWDG_TIMEOUT_MAX_MS \
    ((OAMR_IWDG_PRESCALER_DIV * (OAMR_IWDG_RELOAD + UINT32_C(1)) * UINT32_C(1000)) / OAMR_LSI_MIN_HZ)
/* Longest time one pass of the main loop may take in normal operation. Half
 * the shortest timeout, rounded down to 5 ms. TODO(Evans): measure on the
 * full image (IMU poll, CAN, micro-ROS reconnect). */
#define OAMR_MAIN_LOOP_STALL_BUDGET_MS UINT32_C(45)

_Static_assert(OAMR_IWDG_RELOAD == UINT32_C(399), "IWDG reload for 100 ms at prescaler 8");
_Static_assert(OAMR_IWDG_RELOAD <= UINT32_C(4095), "IWDG reload is 12 bits");
_Static_assert(OAMR_IWDG_TIMEOUT_NOMINAL_MS == OAMR_IWDG_TIMEOUT_MS, "IWDG nominal timeout is the requested one");
_Static_assert(OAMR_IWDG_TIMEOUT_MIN_MS >= UINT32_C(2) * OAMR_MAIN_LOOP_STALL_BUDGET_MS,
               "the shortest IWDG timeout is at least twice the stall budget");

/* ---- Voltage sense: A (always-on bus) and M (soft-start node) ------------ */

/* Each input is a 47 kohm / 3.9 kohm divider: ratio 3.9 / 50.9 = 0.07662. */
#define OAMR_SENSE_R_TOP_OHM UINT32_C(47000)
#define OAMR_SENSE_R_BOTTOM_OHM UINT32_C(3900)
/* VREF+ is the VDDA/VREFP net (UM2407 Rev 6 Table 18, CN7 pin 6); R37 must be
 * removed before an external reference is fed there (caution after Table 18).
 * TODO(Evans): measure VDDA/VREF+ on the robot; 3.3 V is the nominal value. */
#define OAMR_ADC_VREF_MV UINT32_C(3300)
#define OAMR_ADC_RESOLUTION_BITS UINT8_C(16)

/* Reference values for the 8S LiFePO4 pack, used as named parameters and to
 * check headroom; none is a protection limit. */
#define OAMR_SENSE_PACK_EMPTY_MV UINT32_C(20000)
#define OAMR_SENSE_CHARGER_CV_MV UINT32_C(27600)
#define OAMR_SENSE_PACK_FULL_MV UINT32_C(29200)
/* Start-sequence thresholds. TODO(Evans): they come from the Stage 1 rev C
 * rule (A at least 23 V before RESET, M and B below 1 V at rest) and have not
 * been re-confirmed for the current stop design. */
#define OAMR_SENSE_A_START_MIN_MV UINT32_C(23000)
#define OAMR_SENSE_M_DISCHARGED_MAX_MV UINT32_C(1000)

#endif /* OAMR_BOARD_CONFIG_H */

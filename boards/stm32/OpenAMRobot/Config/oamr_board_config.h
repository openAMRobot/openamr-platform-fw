/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BOARD_CONFIG_H
#define OAMR_BOARD_CONFIG_H

/*
 * Board numbers for the NUCLEO-H723ZG base controller: clock tree, timebase,
 * CAN bit timing, watchdog, the A battery voltage sense, the reserved outputs
 * PG0 and PG1 and the transport selection. Plain C, no HAL include,
 * so host tests and the .ioc contract test can read it. A change of board or
 * of one device changes this file (and boards/stm32/OpenAMRobot only), never
 * a file under firmware/.
 *
 * Every value marked TODO(Evans) is a parameter that still needs an owner
 * decision or a measurement; the value given is the default the tests use.
 */

#include "oamr/adc_average.h"
#include "oamr/loop_gate.h"

#include <stdint.h>

#include "oamr_early_boot.h" /* the regulator-ready wait before main(): also used by system_stm32h7xx.c */

/* ---- Clock tree: OpenAMRobot.ioc RCC.* and SystemClock_Config() ---------- */

/* The clock source (HSE), PLL1 dividers and the derived SYSCLK, HCLK and PCLK1
 * are in oamr_clock_config.h, with the choice between the 8 MHz ST-LINK MCO
 * (default) and the 25 MHz crystal X3 (OAMR_HSE_SOURCE). Everything below that
 * depends on a clock reads the derived values from there.
 *
 * Default source, UM2407 Rev 6 section 7.5.1: the 8 MHz MCO of the ST-LINK in
 * bypass mode (SB45 on, SB44/SB46/SB3/SB4 off). UM2407 gives no accuracy for
 * that clock and the ST-LINK has to be powered (not the 3V3-only supply, UM2407
 * section 7.4). TODO(Evans): measure the MCO frequency error against the CAN
 * oscillator tolerance before relying on 500/250 kbit/s on a robot.
 *
 * First power-up item: scope the 8 MHz on the robot's own power with the
 * ST-LINK USB unplugged. If it disappears, HSE has no source on the board as
 * delivered (the crystal X3 is not provided, UM2407 section 7.5.1) and the
 * 25 MHz option X3 is the way to a robot that runs without the ST-LINK
 * (hardware TODO(Evans), docs/hardware/stm32h723/clock-source-x3.md). */
#include "oamr_clock_config.h"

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
/* FDCAN3: lift node, 500 kbit/s, same timing as FDCAN1. */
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

/* ---- Independent watchdog (IWDG1): boot period and run period ------------- */

/* The IWDG has two periods (RM0468 Rev 3, chapter 50):
 *
 *   BOOT  OAMR_IWDG_BOOT_TIMEOUT_MS, about 500 ms. Started right after HAL_Init()
 *         and the boot safe output states, before SystemClock_Config, PWR, the
 *         UARTs, ADC1 and the FDCANs. Nothing refreshes it during init, so a
 *         hang anywhere in init resets the board within one boot period. The
 *         outputs stay low through that reset (they reset to analog, with the
 *         external pull-downs on the reserved outputs).
 *   RUN   OAMR_IWDG_RUN_TIMEOUT_MS, 100 ms (the same as the lift node). Switched
 *         to just before the main loop starts, by rewriting PR and RLR with the
 *         key sequence, waiting (bounded) for the update flags, and refreshing
 *         once. After that only the main loop refreshes, as the last step of a
 *         pass (oamr_loop_gate).
 *
 * The counter runs from the LSI: 32 kHz typical, 29.4 .. 33.6 kHz over
 * -40..125 C and 1.62..3.6 V (DS13313 Rev 5 Table 38, page 117; the start-up
 * time tsu(LSI) is 80 us typical, 130 us maximum).
 *
 *   timeout = prescaler * (reload + 1) / f_LSI
 *
 * One prescaler for both periods, /8 (IWDG_PR code 1, one count = 250 us):
 *   boot  reload 1999: 2000 counts = 500 ms; 476.2 ms at 33.6 kHz, 544.2 at 29.4
 *   run   reload  399:  400 counts = 100 ms;  95.2 ms at 33.6 kHz, 108.8 at 29.4
 * /8 is the smallest prescaler whose 4096 counts reach 1 s (1.024 s), so either
 * timeout can be lengthened later without a prescaler change.
 * The .ioc can hold only one IWDG setting. It holds the RUN values (prescaler 8,
 * reload 399), which are what the generated MX_IWDG1_Init() would produce; that
 * function returns at once because the board code has already started the
 * watchdog (USER CODE IWDG1_Init 0). Window mode is off (the reset value of
 * IWDG_WINR is 0xFFF and the code never writes it).
 *
 * The watchdog is frozen while a debugger halts the core ONLY in a Debug build
 * (DBGMCU_APB4FZ1.IWDG1, set before it starts); a Release build clears that bit
 * explicitly, so a halted core is reset (independent firmware audit, 19 Dec
 * spot-check, option B). The option bytes must leave
 * the IWDG in software mode (IWDG1_HW = 0, the factory default), so that it
 * starts only where this code starts it; a bench item checks that.
 *
 * Boot period, how it is chosen. The owner's rule is 2 to 3 times the measured
 * init time. Init has not been measured yet; the estimate below is from the
 * code and DS13313:
 *   - HAL_Init, MPU, flash latency: microseconds.
 *   - HSE in bypass (the 8 MHz ST-LINK MCO): up to 1 ms to ready; the HAL gives
 *     it 100 ms (HSE_STARTUP_TIMEOUT).
 *   - PLL1 lock: 15 / 50 / 150 us min / typ / max (DS13313 Table 39); the HAL
 *     allows 2 ms.
 *   - PWR supply and voltage scaling (VOSRDY): tens of microseconds.
 *   - 7 UART inits (UART4/5/7/8, USART2/3/6): each a few register writes and the
 *     TEACK/REACK wait: tens of microseconds each, under 1 ms in total.
 *   - 3 FDCAN inits: the init request and the message RAM clear: about 0.1 ms
 *     each.
 *   - ADC1 init and calibration: LDO start-up 10 us, calibration 16,510 ADC
 *     cycles = 0.69 ms at 24 MHz (Table 80): about 1 ms in all.
 *   - TIM13, SPI4, GPIO and EXTI setup: tens of microseconds.
 *   - Ethernet: skipped (OAMR_ETH_ENABLE = 0). With it, HAL_ETH_Init would add up
 *     to 500 ms of waiting for the PHY clock.
 * Total: about 5 ms, between 3 and 10 ms. By the 2 to 3 times rule that is 10 to
 * 30 ms; 500 ms is kept as the boot period until the bench measures the real
 * init time, because the HAL's own legitimate waits (HSE 100 ms, the ADC
 * calibration loop) are far longer than the estimate. TODO(Evans): measure the
 * init time on the robot (first power-up checklist), then set OAMR_IWDG_BOOT_TIMEOUT_MS to
 * 2 to 3 times it and re-check the asserts below.
 *
 * The switch from boot to run happens after init. Its register update takes up
 * to five RC cycles (RM0468 Rev 3, IWDG_SR bits PVU, RVU, WVU: 5 cycles at
 * 29.4 kHz is 0.17 ms). The wait is bounded by OAMR_IWDG_UPDATE_WAIT_MAX_MS; if
 * it expires the code does not refresh, and the boot period runs out and resets
 * the board. The bound is far below the boot period, so the wait itself can
 * never be the thing that keeps a hung board alive. */
#define OAMR_LSI_NOMINAL_HZ UINT32_C(32000)
#define OAMR_LSI_MIN_HZ UINT32_C(29400)
#define OAMR_LSI_MAX_HZ UINT32_C(33600)
#define OAMR_IWDG_PRESCALER_DIV UINT32_C(8)
#define OAMR_IWDG_PR_CODE UINT32_C(1)
#define OAMR_IWDG_RUN_TIMEOUT_MS UINT32_C(100)
#define OAMR_IWDG_BOOT_TIMEOUT_MS UINT32_C(500)
#define OAMR_IWDG_RUN_RELOAD \
    ((OAMR_IWDG_RUN_TIMEOUT_MS * OAMR_LSI_NOMINAL_HZ) / (OAMR_IWDG_PRESCALER_DIV * UINT32_C(1000)) - UINT32_C(1))
#define OAMR_IWDG_BOOT_RELOAD \
    ((OAMR_IWDG_BOOT_TIMEOUT_MS * OAMR_LSI_NOMINAL_HZ) / (OAMR_IWDG_PRESCALER_DIV * UINT32_C(1000)) - UINT32_C(1))
#define OAMR_IWDG_TIMEOUT_AT(reload, hz) \
    ((OAMR_IWDG_PRESCALER_DIV * ((reload) + UINT32_C(1)) * UINT32_C(1000)) / (hz))
#define OAMR_IWDG_RUN_TIMEOUT_NOMINAL_MS OAMR_IWDG_TIMEOUT_AT(OAMR_IWDG_RUN_RELOAD, OAMR_LSI_NOMINAL_HZ)
/* Shortest timeout (fastest LSI) and longest (slowest LSI). */
#define OAMR_IWDG_RUN_TIMEOUT_MIN_MS OAMR_IWDG_TIMEOUT_AT(OAMR_IWDG_RUN_RELOAD, OAMR_LSI_MAX_HZ)
#define OAMR_IWDG_RUN_TIMEOUT_MAX_MS OAMR_IWDG_TIMEOUT_AT(OAMR_IWDG_RUN_RELOAD, OAMR_LSI_MIN_HZ)
#define OAMR_IWDG_BOOT_TIMEOUT_NOMINAL_MS OAMR_IWDG_TIMEOUT_AT(OAMR_IWDG_BOOT_RELOAD, OAMR_LSI_NOMINAL_HZ)
#define OAMR_IWDG_BOOT_TIMEOUT_MIN_MS OAMR_IWDG_TIMEOUT_AT(OAMR_IWDG_BOOT_RELOAD, OAMR_LSI_MAX_HZ)
#define OAMR_IWDG_BOOT_TIMEOUT_MAX_MS OAMR_IWDG_TIMEOUT_AT(OAMR_IWDG_BOOT_RELOAD, OAMR_LSI_MIN_HZ)
/* Longest wait for PVU, RVU and WVU to clear after a PR/RLR write. */
#define OAMR_IWDG_UPDATE_WAIT_MAX_MS UINT32_C(2)
/* The init time estimated from the code (see above). TODO(Evans): replace by the
 * bench measurement. */
#define OAMR_INIT_TIME_ESTIMATE_MS UINT32_C(5)
/* Longest time one pass of the main loop may take in normal operation. Half
 * the shortest run timeout, rounded down to 5 ms. TODO(Evans): measure on the
 * full image (IMU poll, CAN, micro-ROS reconnect). */
#define OAMR_MAIN_LOOP_STALL_BUDGET_MS UINT32_C(45)

_Static_assert(OAMR_IWDG_PRESCALER_DIV == UINT32_C(8) && OAMR_IWDG_PR_CODE == UINT32_C(1), "IWDG prescaler /8 is PR code 1");
_Static_assert(OAMR_IWDG_RUN_RELOAD == UINT32_C(399), "IWDG run reload for 100 ms at prescaler 8");
_Static_assert(OAMR_IWDG_BOOT_RELOAD == UINT32_C(1999), "IWDG boot reload for 500 ms at prescaler 8");
_Static_assert(OAMR_IWDG_RUN_RELOAD <= UINT32_C(4095) && OAMR_IWDG_BOOT_RELOAD <= UINT32_C(4095), "IWDG reload is 12 bits");
_Static_assert(OAMR_IWDG_RUN_TIMEOUT_NOMINAL_MS == OAMR_IWDG_RUN_TIMEOUT_MS, "IWDG nominal run timeout is the requested one");
_Static_assert(OAMR_IWDG_BOOT_TIMEOUT_NOMINAL_MS == OAMR_IWDG_BOOT_TIMEOUT_MS, "IWDG nominal boot timeout is the requested one");
_Static_assert(OAMR_IWDG_RUN_TIMEOUT_MIN_MS >= UINT32_C(2) * OAMR_MAIN_LOOP_STALL_BUDGET_MS,
               "the shortest IWDG run timeout is at least twice the stall budget");
_Static_assert(OAMR_IWDG_BOOT_TIMEOUT_MS > OAMR_IWDG_RUN_TIMEOUT_MS, "the boot period is longer than the run period");
_Static_assert(OAMR_IWDG_BOOT_TIMEOUT_MIN_MS >= UINT32_C(3) * OAMR_INIT_TIME_ESTIMATE_MS,
               "the shortest boot period is at least three times the estimated init time");
_Static_assert(OAMR_IWDG_UPDATE_WAIT_MAX_MS >= UINT32_C(1), "the bounded wait is at least one HAL tick");
_Static_assert(UINT32_C(5) * UINT32_C(1000000) / OAMR_LSI_MIN_HZ < OAMR_IWDG_UPDATE_WAIT_MAX_MS * UINT32_C(1000),
               "five LSI cycles at the slowest LSI fit in the bounded wait");
_Static_assert(OAMR_IWDG_UPDATE_WAIT_MAX_MS * UINT32_C(10) <= OAMR_IWDG_BOOT_TIMEOUT_MIN_MS,
               "the bounded wait is at most a tenth of the shortest boot period");
_Static_assert(OAMR_IWDG_BOOT_TIMEOUT_MIN_MS > OAMR_INIT_TIME_ESTIMATE_MS + OAMR_IWDG_UPDATE_WAIT_MAX_MS,
               "init plus the bounded switch wait fits in the boot period");

/* ---- Voltage sense: A, the battery voltage ------------------------------ */

/* Architecture E (7.17-K): the stop circuit is fully hardwired (a safety relay and two contactors in series, with
 * direct switch-on), so the firmware neither switches it nor reads its contacts. The one analog input left is A,
 * the battery voltage on PA3 (ADC1_INP15), read for diagnostics and as a backup for FW-6. It is not a safety
 * input and nothing in the stop path depends on it.
 *
 * The input is a 47 kohm / 3.9 kohm divider: ratio 3.9 / 50.9 = 0.076621. At 32 V the ADC pin sees
 * 32 x 3.9 / 50.9 = 2.452 V (code 3043 of 4095 at 12 bits); the converter full scale of 3.3 V is 43.07 V at
 * the input. */
#define OAMR_SENSE_R_TOP_OHM UINT32_C(47000)
#define OAMR_SENSE_R_BOTTOM_OHM UINT32_C(3900)
/* VREF+ is the VDDA/VREFP net (UM2407 Rev 6 Table 18, CN7 pin 6); R37 must be
 * removed before an external reference is fed there (caution after Table 18).
 * TODO(Evans): measure VDDA/VREF+ on the robot; 3.3 V is the nominal value. */
#define OAMR_ADC_VREF_MV UINT32_C(3300)
#define OAMR_ADC_RESOLUTION_BITS UINT8_C(12)

/* ADC front end, hardware (documented here, the values are the owner's decision):
 *   - the divider is 47 kohm / 3.9 kohm, 0.1 % resistors;
 *   - 100 nF X7R from the ADC pin to ground, close to the pin;
 *   - a low-leakage diode clamp pair (for example BAV199) from the pin to 3.3 V and to ground. Not Schottky
 *     diodes: their leakage when warm shifts a reading by tenths of a volt through the divider.
 *
 * Why the 100 nF: the divider looks like 3.6 kohm to the converter, so the pin has a time constant of
 * 3.6 kohm x 100 nF = 0.36 ms (about 440 Hz), and the capacitor, not the divider, supplies the sampling charge.
 * The internal sample capacitor is 4 pF (DS13313 Rev 5 Table 80), a ratio of 4e-5, so one sample moves the pin
 * by at most 2.4 V x 4e-5 = 0.1 mV, 0.12 LSB of a 12-bit code (0.8 mV at the pin). The long sampling time then
 * only has to settle the converter's own input, not the 3.6 kohm source.
 *
 * 12 bits: one code is 3.3 V / 4096 = 0.81 mV at the pin and 10.5 mV at the input (43.07 V / 4096), fine for
 * a diagnostic reading of a 20 to 29 V pack. Full-scale code 4095. */

/* Reference values for the 8S LiFePO4 pack, used to check headroom; none is a
 * protection limit. TODO(Evans): confirm the pack figures. */
#define OAMR_SENSE_PACK_EMPTY_MV UINT32_C(20000)
#define OAMR_SENSE_CHARGER_CV_MV UINT32_C(27600)
#define OAMR_SENSE_PACK_FULL_MV UINT32_C(29200)

/* How A is sampled: one ADC1 regular conversion of one channel (rank 1, ADC1_INP15 on PA3), started by software
 * and waited for by polling the end-of-conversion flag (no scan, no continuous mode, no DMA, no interrupt). The
 * conversion is repeated OAMR_SENSE_AVG_SAMPLES times in one call and the samples are averaged in firmware
 * (oamr_adc_average).
 *
 * ADC clock: the AHB clock divided by 4, 24 MHz (ADC_CLOCK_SYNC_PCLK_DIV4);
 * DS13313 Table 80 allows up to 25 MHz with BOOST = 10 and the HAL selects the
 * boost setting from the clock. Sampling time: the longest the converter
 * offers, 810.5 cycles (DS13313 Table 80, tS), so the pin capacitor has ample
 * time to refill the sample capacitor. Conversion time at 12 bits is
 * tS + 0.5 + N/2 = 810.5 + 0.5 + 6 = 817 cycles (Table 80, tCONV) = 34.0 us. */
#define OAMR_ADC_CLOCK_HZ (OAMR_HCLK_HZ / UINT32_C(4))
#define OAMR_ADC_CONVERSION_CYCLES UINT32_C(817)
#define OAMR_ADC_CONVERSION_NS \
    ((OAMR_ADC_CONVERSION_CYCLES * UINT32_C(1000000)) / (OAMR_ADC_CLOCK_HZ / UINT32_C(1000)))
#define OAMR_SENSE_CHANNELS UINT32_C(1)
/* N, the number of conversions averaged per reading. 16 is a power of two that cuts uncorrelated converter
 * noise by 4 (2 bits) and costs 16 conversions = 0.54 ms. One 12-bit code is 10.5 mV at the input, so
 * averaging removes converter noise, not a systematic offset. TODO(Evans): tune on the bench. */
#define OAMR_SENSE_AVG_SAMPLES UINT32_C(16)
#define OAMR_SENSE_WINDOW_US \
    ((OAMR_SENSE_AVG_SAMPLES * OAMR_SENSE_CHANNELS * OAMR_ADC_CONVERSION_NS) / UINT32_C(1000))
/* One reading every 20 ms (the 50 Hz loop of the drive), and a reading older
 * than three periods counts as not fresh. */
#define OAMR_SENSE_PERIOD_MS UINT32_C(20)
#define OAMR_SENSE_MAX_AGE_MS UINT32_C(60)
/* Longest wait for one conversion; a reading that exceeds it is abandoned. */
#define OAMR_SENSE_CONVERSION_TIMEOUT_MS UINT32_C(2)

_Static_assert(OAMR_ADC_CLOCK_HZ == UINT32_C(24000000), "ADC clock is 24 MHz");
_Static_assert(OAMR_ADC_CLOCK_HZ <= UINT32_C(25000000), "ADC clock within the BOOST = 10 limit of DS13313 Table 80");
_Static_assert(OAMR_ADC_RESOLUTION_BITS == UINT8_C(12), "the sense ADC runs at 12 bits");
_Static_assert(OAMR_ADC_CONVERSION_CYCLES == UINT32_C(810) + UINT32_C(7), "tS + 0.5 + N/2 = 817 cycles at 12 bits");
_Static_assert(OAMR_ADC_CONVERSION_NS == UINT32_C(34041), "conversion time is 34.0 us");
_Static_assert(OAMR_SENSE_CHANNELS == UINT32_C(1), "one channel is sampled: A");
_Static_assert(OAMR_SENSE_AVG_SAMPLES >= UINT32_C(1) && OAMR_SENSE_AVG_SAMPLES <= OAMR_ADC_AVERAGE_MAX_SAMPLES,
               "the sample count is within the averaging limit");
_Static_assert(OAMR_SENSE_WINDOW_US == UINT32_C(544), "one reading takes 0.54 ms");
_Static_assert(OAMR_SENSE_WINDOW_US < OAMR_MAIN_LOOP_STALL_BUDGET_MS * UINT32_C(1000),
               "one reading fits in the main-loop stall budget");
_Static_assert(OAMR_SENSE_CONVERSION_TIMEOUT_MS < OAMR_MAIN_LOOP_STALL_BUDGET_MS,
               "one failed conversion cannot use up the stall budget");
_Static_assert(OAMR_SENSE_MAX_AGE_MS < OAMR_IWDG_RUN_TIMEOUT_MIN_MS, "a stale reading is noticed before the watchdog period ends");

/* ---- The clock proof (firmware/timebase/include/oamr/tick_clock.h) ------------- */

/* Time is reconstructed from the HAL tick, so an OK clock status does not show that TIM13 runs
 * (independent firmware audit, 19 Dec spot-check). The loop acts on time only while the proof is
 * fresh: the running difference between the TIM13 count and the HAL tick over proven steps stays
 * within OAMR_CLOCK_REFERENCE_TOLERANCE_MS, and a window of OAMR_CLOCK_PROOF_WINDOW_MS of such steps
 * has completed within the last OAMR_CLOCK_PROOF_MAX_AGE_MS. These repeat the module's defaults
 * (window = 10 tolerances, age = 4 windows); the asserts below keep the two in step with the
 * watchdog. A step proves the counter only if its raw delta is within the tolerance of the elapsed
 * reference time with no whole wrap inferred. A running counter does that for any gap up to
 * OAMR_CLOCK_MAX_PROVEN_GAP_MS (the range less the tolerance, 63 ms); a stopped one does it only
 * for a gap within the tolerance, where its missing progress shows at once. A loop slower than the
 * gap, or a stopped counter sampled at 3 ms or more, never proves the counter and stops refreshing
 * the watchdog when the proof goes stale. */
#define OAMR_CLOCK_PROOF_WINDOW_MS (UINT32_C(10) * OAMR_CLOCK_REFERENCE_TOLERANCE_MS)
#define OAMR_CLOCK_PROOF_MAX_AGE_MS (UINT32_C(4) * OAMR_CLOCK_PROOF_WINDOW_MS)
#define OAMR_CLOCK_MAX_PROVEN_GAP_MS \
    ((((UINT32_C(1) << OAMR_TIM13_COUNTER_BITS) - UINT32_C(1)) - \
      (OAMR_CLOCK_REFERENCE_TOLERANCE_MS * (OAMR_TIM13_TICK_HZ / UINT32_C(1000)))) / (OAMR_TIM13_TICK_HZ / UINT32_C(1000)))

_Static_assert(OAMR_CLOCK_PROOF_MAX_AGE_MS < OAMR_IWDG_RUN_TIMEOUT_MIN_MS,
               "a stale clock proof is noticed before the watchdog period ends");
_Static_assert(OAMR_CLOCK_PROOF_WINDOW_MS < OAMR_CLOCK_PROOF_MAX_AGE_MS, "a proof window fits in the proof age");
/* The clock starts UNPROVEN (independent firmware audit, 19 Dec round-4 spot-check): the loop does not refresh until a
 * window of OAMR_CLOCK_PROOF_WINDOW_MS of proven time has completed after the first sample, and then only on new checked
 * progress of the HAL tick. The first refresh therefore comes one window after the loop starts (plus one pass of the
 * stall budget at worst), and that has to come before the first run period ends. */
_Static_assert(OAMR_CLOCK_PROOF_WINDOW_MS + OAMR_MAIN_LOOP_STALL_BUDGET_MS < OAMR_IWDG_RUN_TIMEOUT_MIN_MS,
               "the first proof window completes before the first run period of the watchdog ends");
_Static_assert(OAMR_CLOCK_MAX_PROVEN_GAP_MS >= UINT32_C(45), "a loop pass of up to the 45 ms stall budget still proves the counter");

/* ---- Reserved outputs PG0 and PG1 ----------------------------------------- */

/* Architecture E (7.17-K) has no firmware-driven contactor control: the CYCLE and MAKE outputs of the earlier
 * design are gone. PG0 and PG1 stay reserved as plain push-pull outputs (RESERVED_OUT_PG0 and RESERVED_OUT_PG1,
 * oamr_board_pins.h), held low from reset and at every watchdog trip, and nothing in the firmware ever drives
 * them high. The boot safe-output code, the internal pull-down and the boot test that they stay low are kept.
 * TODO(Evans): the external pull-down value, if one is fitted; no part is connected to these pins now. */
#define OAMR_RESERVED_OUT_INACTIVE_LEVEL UINT32_C(0)

/* ---- Debounced inputs ------------------------------------------------------ */

/* Y32_IN (PC8): the PNOZ s3 semiconductor output Y32 behind an optocoupler (oamr_board_pins.h): PC8 LOW means the safety
 * contacts are CLOSED (Y32 high: PNOZ s3 operating manual 21395-EN, "Status indicators": "Safety contacts are closed and
 * semiconductor output Y32 carries a high signal"), HIGH means open, Y32 off, a broken wire or an open opto. The level is
 * read in the main loop and debounced with the portable debouncer (firmware/safety_io, debounce.h), which starts "unknown";
 * EXTI only counts edges. board_io_y32_contacts() applies OAMR_Y32_CONTACTS_CLOSED_LEVEL and returns unknown, open or
 * closed. The Y32 rule of step 2.2: "open" or "unknown" is a stop after the 10 ms debounce (50 ms to the first ZLAC
 * disable frame, debounce included); "closed" never enables anything by itself, a fresh firmware enable is still needed. The stop
 * logic is not in this layer; it only reports the debounced contacts.
 *
 * The stable time is 10 ms, accepted by the owner (17 Dec). It leaves most of the 50 ms Y32 stop budget for the loop pass and
 * the CAN frames. A pass that finds the previous sample older than OAMR_INPUT_MAX_SAMPLE_GAP_US throws a debounced state back to
 * unknown; the gap is above the stall budget so a normal pass never does that. */
#define OAMR_Y32_STABLE_US UINT32_C(10000)
#define OAMR_Y32_STOP_BUDGET_MS UINT32_C(50)
#define OAMR_INPUT_MAX_SAMPLE_GAP_US UINT32_C(50000)

_Static_assert(OAMR_Y32_STABLE_US >= UINT32_C(1), "the Y32 stable time is at least 1 us");
_Static_assert(OAMR_Y32_STABLE_US < OAMR_INPUT_MAX_SAMPLE_GAP_US, "a debounce longer than the sampling gap could never complete");
_Static_assert(OAMR_Y32_STABLE_US < OAMR_Y32_STOP_BUDGET_MS * UINT32_C(1000), "the debounce alone fits in the 50 ms Y32 stop budget");
_Static_assert(OAMR_INPUT_MAX_SAMPLE_GAP_US > OAMR_MAIN_LOOP_STALL_BUDGET_MS * UINT32_C(1000),
               "a pass within the stall budget never counts as a gap");
_Static_assert(OAMR_INPUT_MAX_SAMPLE_GAP_US < OAMR_IWDG_RUN_TIMEOUT_MIN_MS * UINT32_C(1000),
               "a gap is noticed before the watchdog trips");

/* ---- Main loop ------------------------------------------------------------ */

/* The watchdog is refreshed at the end of a pass only if every check in this
 * set ran and passed in that pass (oamr_loop_gate). The communication check is
 * added when the serial and CAN service exists. The inputs check is the debounced Y32 input being sampled with a
 * clock that did not go backwards (an input that is still unknown passes it: unknown is handled by the stop logic). */
#define OAMR_LOOP_REQUIRED_CHECKS \
    ((uint32_t)OAMR_LOOP_CHECK_CLOCK | (uint32_t)OAMR_LOOP_CHECK_INPUTS | (uint32_t)OAMR_LOOP_CHECK_SENSE)

/* ---- Ethernet -------------------------------------------------------------- */

/* Ethernet stays configured in the .ioc and in the generated MX_ETH_Init(), but
 * the function returns at once (USER CODE ETH_Init 0 in main.c) while this is
 * 0. Nothing in Phase 1 uses Ethernet, HAL_ETH_Init waits up to 500 ms for the
 * PHY clock (ETH_SWRESET_TIMEOUT), and Ethernet has a known hard fault. Set it
 * to 1 only once that fault is fixed. HAL_ETH_Start is never called here. */
#define OAMR_ETH_ENABLE UINT32_C(0)

/* ---- micro-ROS transport: the single selection point ---------------------- */

/* micro-ROS (step 2.4 implements the client) talks to the host over a UART, on the bench and on the robot; USB and
 * Ethernet are not part of the plan. This is the one place that names which UART; the byte path sits behind one
 * adapter (oamr/byte_transport.h, App/Src/board_transport.c), so switching it touches this value and that adapter,
 * never the core. The default is BENCH; the robot image is built with the CMake cache variable OAMR_MICROROS_UART=ROBOT
 * (preset Release-Robot), which passes -DOAMR_MICROROS_UART=OAMR_MICROROS_UART_ROBOT.
 *   OAMR_MICROROS_UART_BENCH  USART3 on PD8/PD9 through the ST-LINK virtual COM port (UM2407, SB12 and SB19)
 *   OAMR_MICROROS_UART_ROBOT  UART9 on PD14 (RX) and PD15 (TX), AF11 (DS13313 Rev 5 Table 8), Zio CN7-16 and CN7-18, no
 *                             flow control, 3.3 V logic, wired to the UART header of the Seeed reComputer Robotics J4011
 *                             (docs/hardware/stm32h723/y32-and-robot-uart-proposal.md, approved by the owner)
 * Both UARTs are initialised in both builds (the generated init); only the selected one has the receive interrupt and the
 * ring. The sensor UARTs (UART4, UART5, UART7, UART8, USART2, USART6) are initialised and have none. */
#define OAMR_MICROROS_UART_BENCH 1
#define OAMR_MICROROS_UART_ROBOT 2
#ifndef OAMR_MICROROS_UART
#define OAMR_MICROROS_UART OAMR_MICROROS_UART_BENCH
#endif

/* Baud rate of the micro-ROS UART, bench and robot: 8N1. 115200 for bring-up; the plan is 921600 once the link is stable.
 * It is a BUILD SETTING: the CMake cache variable OAMR_MICROROS_UART_BAUD (115200, 230400, 460800 or 921600; default 115200;
 * presets Release-Robot and Release-Robot-921600) passes OAMR_MICROROS_UART_BAUD_BUILD, which feeds the named parameter
 * OAMR_MICROROS_UART_BAUD below. The generated init (main.c, the .ioc) always holds OAMR_MICROROS_UART_BAUD_DEFAULT; when
 * the build asks for another rate board_transport_init() writes the baud-rate register of the selected UART from the
 * kernel clock (the same arithmetic as the HAL), so a CubeMX regeneration cannot change the rate. test_ioc_contract
 * checks the .ioc and main.c against the default. TODO(Evans): the rate micro-ROS will use once stable. */
#define OAMR_MICROROS_UART_BAUD_DEFAULT_VALUE 115200
#define OAMR_MICROROS_UART_BAUD_DEFAULT UINT32_C(115200)
#ifdef OAMR_MICROROS_UART_BAUD_BUILD
#define OAMR_MICROROS_UART_BAUD_VALUE OAMR_MICROROS_UART_BAUD_BUILD /* a plain number, usable in #if */
#else
#define OAMR_MICROROS_UART_BAUD_VALUE OAMR_MICROROS_UART_BAUD_DEFAULT_VALUE
#endif
#define OAMR_MICROROS_UART_BAUD ((uint32_t)OAMR_MICROROS_UART_BAUD_VALUE)
#if OAMR_MICROROS_UART_BAUD_VALUE != 115200 && OAMR_MICROROS_UART_BAUD_VALUE != 230400 && \
    OAMR_MICROROS_UART_BAUD_VALUE != 460800 && OAMR_MICROROS_UART_BAUD_VALUE != 921600
#error "the micro-ROS baud rate is one of 115200, 230400, 460800, 921600"
#endif

#if OAMR_MICROROS_UART == OAMR_MICROROS_UART_BENCH
#define OAMR_MICROROS_UART_LABEL "BENCH_USART3_VCP"
#define OAMR_MICROROS_UART_INSTANCE_NAME "USART3"
#elif OAMR_MICROROS_UART == OAMR_MICROROS_UART_ROBOT
#define OAMR_MICROROS_UART_LABEL "ROBOT_UART9_PD14_PD15"
#define OAMR_MICROROS_UART_INSTANCE_NAME "UART9"
#else
#error "OAMR_MICROROS_UART must be OAMR_MICROROS_UART_BENCH or OAMR_MICROROS_UART_ROBOT"
#endif

/* Receive ring of the micro-ROS UART: a power of two. 115200 baud is 11 520 bytes/s, so 1024 bytes hold 89 ms, more
 * than four loop periods (20 ms) and about two watchdog run periods; a byte that finds the ring full is dropped and
 * counted (nothing unread is overwritten). TODO(Evans): size it from the micro-ROS message sizes in step 2.4. */
#define OAMR_TRANSPORT_RX_RING_BYTES UINT32_C(1024)
/* Longest a transmit call may spend sending (HAL ticks, 1 ms each): 8 ms is 92 bytes at 115200 baud and a fifth of the
 * 45 ms stall budget. */
#define OAMR_TRANSPORT_WRITE_TIMEOUT_MS UINT32_C(8)

_Static_assert(OAMR_TRANSPORT_RX_RING_BYTES >= UINT32_C(2) && (OAMR_TRANSPORT_RX_RING_BYTES & (OAMR_TRANSPORT_RX_RING_BYTES - UINT32_C(1))) == 0u,
               "the receive ring size is a power of two");
_Static_assert(OAMR_TRANSPORT_WRITE_TIMEOUT_MS < OAMR_MAIN_LOOP_STALL_BUDGET_MS, "a transmit call fits in the stall budget");

#endif /* OAMR_BOARD_CONFIG_H */

# Clock source: 8 MHz ST-LINK MCO (default) or 25 MHz crystal X3

The base controller can take its clock from two sources. Both give the same system clock, the same
FDCAN kernel clock and the same peripheral clocks. The choice is one build option in one file,
`boards/stm32/OpenAMRobot/Config/oamr_clock_config.h`; nothing under `firmware/` knows about it.

| | `STLINK_MCO_8MHZ` (default) | `X3_25MHZ` |
|---|---|---|
| source of HSE | MCO of the on-board ST-LINK, 8 MHz | 25 MHz crystal X3 |
| HSE mode | bypass (`RCC_HSE_BYPASS`) | crystal (`RCC_HSE_ON`) |
| board state | as delivered | hardware change by the owner (below) |
| PLL1 DIVM / DIVN / DIVP / DIVQ / DIVR | 2 / 96 / 2 / 8 / 2 | 25 / 384 / 2 / 8 / 2 |
| PLL1 input (ref1_ck), PLL1RGE | 4 MHz, code 2 (4 to 8 MHz) | **1 MHz**, code 0 (1 to 2 MHz) |
| VCO | 384 MHz | 384 MHz |
| SYSCLK (pll1_p_ck) | 192 MHz | 192 MHz |
| FDCAN kernel clock (pll1_q_ck) | 48 MHz | 48 MHz |
| HCLK, PCLK1, TIM13 tick, ADC clock | 96 MHz, 48 MHz, 1 MHz, 24 MHz | the same |

Build: `cmake --preset Release` (default) or `cmake --preset Release-X3` (the CMake cache variable
`OAMR_HSE_SOURCE` is `X3_25MHZ`; empty keeps the default). The variable becomes `-DOAMR_HSE_SOURCE=OAMR_HSE_SOURCE_X3_25MHZ`
for every source file, including the HAL, which takes `HSE_VALUE` from the same header. The default image is
byte-identical to the one built before this option existed (same SHA-256).

## Hardware change for X3 (the owner's, nothing here changes a board)

UM2407 Rev 6 section 7.5.1 (page 26) and Table 14 (solder bridge and jumper configuration):

- crystal X3: 25 MHz, 6 pF, 20 ppm, **not provided** (it has to be fitted);
- SB3 and SB4 on (they connect PF0/PH0 and PF1/PH1 to X3);
- C69 and C70 fitted, 5.6 pF each;
- SB45 off (the ST-LINK MCO is then not connected to PF0/PH0);
- SB44 and SB46 off.

The measurement of the present clock on VIN and E5V without USB and the decision between MCO, X3 and
an internal clock are platform-fw issue #67 (open); this option is the firmware side of the X3 answer
and does not decide it.

## PLL arithmetic

ref1_ck = HSE / DIVM, VCO = ref1_ck x DIVN, SYSCLK = VCO / DIVP, FDCAN kernel = VCO / DIVQ. The fractional
divider is not used (`FRACN` = 0).

Limits used (all checked by `static_assert` in the header):

| Limit | Value | Source |
|---|---|---|
| DIVM1 | 1 to 63 | RM0468 Rev 3 section 8.7.10 (RCC_PLLCKSELR), page 378 |
| DIVN1 | 4 to 512 | RM0468 section 8.7.12 (RCC_PLL1DIVR), page 383 |
| DIVP1 | 1 or even, up to 128 | RM0468 section 8.7.12 |
| ref1_ck range selected by PLL1RGE | 00: 1 to 2 MHz, 01: 2 to 4, 10: 4 to 8, 11: 8 to 16 MHz | RM0468 section 8.7.11 (RCC_PLLCFGR), page 381 |
| VCO, wide range (PLL1VCOSEL = 0) | 192 to 836 MHz | RM0468 section 8.7.11; DS13313 Rev 5 Table 39 (fVCO_OUT) |
| PLL input clock, wide VCO range | **2 to 16 MHz** | DS13313 Rev 5 Table 39 (fPLL_IN), page 118 |
| pll1_p_ck at voltage scale VOS2 | up to 300 MHz | DS13313 Rev 5 Table 39 |
| HSE, external clock (bypass) | 4 to 50 MHz | DS13313 Rev 5 Table 31 |
| HSE, crystal | 4 to 50 MHz; start-up tSU(HSE) typ 2 ms (measured with an 8 MHz crystal) | DS13313 Rev 5 Table 33 |

Default source: 8 MHz / 2 = 4 MHz (inside the DS13313 range and PLL1RGE code 2), x 96 = 384 MHz (inside
192 to 836 MHz), / 2 = 192 MHz (below 300 MHz), / 8 = 48 MHz.

25 MHz source: the target ratio is 384 / 25, so an integer DIVN needs DIVM to be a multiple of 25. The
exhaustive search in `test_clock_config.c` (every DIVM 1 to 63, DIVN 4 to 512, DIVP 1 or even, DIVQ 1 to 128, with
the RM0468 limits) finds exactly two integer settings that give 192 MHz and 48 MHz: DIVM 25, DIVN 384,
DIVP 2, DIVQ 8 (VCO 384 MHz), and DIVM 25, DIVN 192, DIVP 1, DIVQ 4 (VCO 192 MHz, the bottom edge of the
wide range). **Both put 1 MHz at the PLL input.** RM0468 allows that (PLL1RGE 00), but DS13313 Table 39
states a PLL input clock of 2 to 16 MHz, so the PLL is not characterised there. The option uses DIVM 25,
DIVN 384, DIVP 2 because it keeps every downstream clock exactly on its design value, and the header
records the data sheet gap in `OAMR_PLL1_VCI_IN_DS_RANGE` (0 for X3, checked by the tests).

Alternatives that stay inside the data sheet input range need the fractional divider and are not exact
(RCC_PLL1FRACR holds FRACN, the multiplier is DIVN + FRACN / 8192):

| DIVM | ref1_ck | DIVN | FRACN | SYSCLK | error | FDCAN kernel |
|---|---|---|---|---|---|---|
| 3 | 8.333 MHz (PLL1RGE 11) | 46 | 655 | 191.99982 MHz | -0.95 ppm | 47.99995 MHz |
| 5 | 5 MHz (PLL1RGE 10) | 76 | 6554 | 192.00012 MHz | +0.64 ppm | 48.00003 MHz |

The second row is the setting named in platform-fw issue #67. Neither is exact because 0.8 x 8192 and
0.08 x 8192 are not integers. DS13313 Table 39 gives the sigma-delta (fractional) lock time for an input of
8 MHz or more. Which one to build, if the DS13313 minimum is to be respected, is a decision for the owner
(TODO(Evans)); the error is below 1 ppm, and whether that matters for the CAN bit rate is not argued here
(the CAN oscillator tolerance is not cited in this branch). The 8.333 MHz row is exercised by `test_fractional_alternative_for_25_mhz` as arithmetic only: no
firmware option implements it, and Renode's RCC model does not use FRACN either.

## What is checked, and what is not

- Host tests (`tests/host/base_io/test_clock_config.c`, built once per source, with ASan and UBSan): the numbers
  of each source, equal downstream clocks, rejected illegal settings, the exhaustive search, the fractional
  alternative; the header's own `_Static_assert`s run in both builds.
- `test_ioc_contract` compares the .ioc with the **default** source (PH0 as external clock source, DIVM1 2,
  DIVN1 96, VCO 384 MHz, FDCAN 48 MHz).
- The Renode boot test (docs/guides/renode-h723.md) builds the HSE frequency of the platform from the same
  header, so a mismatch between the firmware's clock and the model's HSE shows up as a wrong HAL tick.
- **Not checked:** that a crystal oscillates, its start-up time and drive level on the real board, the PLL
  lock and jitter at a 1 MHz input, and the effect on the CAN bit timing. They need the hardware change and
  the first power-up session.

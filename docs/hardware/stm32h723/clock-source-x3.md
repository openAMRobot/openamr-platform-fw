# Clock source: 8 MHz ST-LINK MCO (default) or 25 MHz crystal X3

The base controller can take its clock from two sources. Both give the same system clock (to within 1 ppm), the same
FDCAN kernel clock and the same peripheral clocks. The choice is one build option in one file,
`boards/stm32/OpenAMRobot/Config/oamr_clock_config.h`; nothing under `firmware/` knows about it.

| | `STLINK_MCO_8MHZ` (default) | `X3_25MHZ` |
|---|---|---|
| source of HSE | MCO of the on-board ST-LINK, 8 MHz | 25 MHz crystal X3 |
| HSE mode | bypass (`RCC_HSE_BYPASS`) | crystal (`RCC_HSE_ON`) |
| board state | as delivered | hardware change by the owner (below) |
| PLL1 DIVM / DIVN / FRACN / DIVP / DIVQ / DIVR | 2 / 96 / 0 / 2 / 8 / 2 | **2 / 30 / 5898** / 2 / 8 / 2 |
| PLL1 input (ref1_ck), PLL1RGE | 4 MHz, code 2 (4 to 8 MHz) | 12.5 MHz, code 3 (8 to 16 MHz) |
| mode | integer | fractional (PLL1FRACEN set) |
| VCO | 384 MHz | 383.999633 MHz (-0.96 ppm) |
| SYSCLK (pll1_p_ck) | 192 MHz | 191.999816 MHz |
| FDCAN kernel clock (pll1_q_ck) | 48 MHz | 47.999954 MHz |
| HCLK, PCLK1 | 96 MHz, 48 MHz | 95.999908 MHz, 47.999954 MHz |
| TIM13 tick, ADC clock | 1 MHz, 24 MHz | design values of the 8 MHz source; -0.96 ppm in fact |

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

ref1_ck = HSE / DIVM, VCO = ref1_ck x (DIVN + FRACN / 2^13) (RM0468 Rev 3 section 8.5.5, page 330; FRACN1 is the 13-bit
field RCC_PLL1FRACR bits 15:3, section 8.7.13), SYSCLK = VCO / DIVP, FDCAN kernel = VCO / DIVQ. The default source
uses integer mode (FRACN = 0).

**X3, fractional: DIVM 2, DIVN 30, FRACN 5898** (decided by the owner; platform-fw issue #67 first named DIVM 5, DIVN 76,
FRACN 6554, a 5 MHz input, which is outside the 8 MHz input condition of the data sheet's sigma-delta lock time):

- ref1_ck = 25 MHz / 2 = 12.5 MHz (PLL1RGE code 3, 8 to 16 MHz, RM0468 section 8.7.11);
- the ideal fraction is (384 / 12.5 - 30) x 8192 = 0.72 x 8192 = 5898.24; the register holds integers, FRACN = 5898;
- VCO = 12 500 000 x (30 + 5898 / 8192) = 375 000 000 + 8 999 633.79 = 383 999 633 Hz (whole hertz), -367 Hz, -0.96 ppm;
- SYSCLK = 383 999 633 / 2 = 191 999 816 Hz; PLL1 Q = 383 999 633 / 8 = 47 999 954 Hz; HCLK = 95 999 908 Hz;
  PCLK1 = 47 999 954 Hz.

FRACN 5897 and 5899 are both further from 384 MHz; 5898 is the nearest (`test_search_of_fractional_settings_for_25_mhz`).
The header keeps two sets of names: the nominal clocks (`OAMR_SYSCLK_HZ` and so on, 192 / 48 / 96 / 48 MHz, which every
timing parameter uses) and the actual ones (`OAMR_*_ACTUAL_HZ`, from the arithmetic above), with a static assert that the
VCO is within 1 ppm (`OAMR_CLOCK_MAX_ERROR_PPB` = 1000; X3 is 955 ppb) and one that a fractional setting has a PLL input of
8 MHz or more.

**Register sequence** (RM0468 section 8.5.5, "PLL initialization phase", pages 328 and 329): the PLL is off; for
fractional mode FRACN is set to its value and then PLL1FRACEN to 1; then PLL1ON. The vendored HAL
(`HAL_RCC_OscConfig`) does exactly this: `__HAL_RCC_PLLFRACN_DISABLE`, `__HAL_RCC_PLLFRACN_CONFIG`,
`__HAL_RCC_PLLFRACN_ENABLE`, then `__HAL_RCC_PLL_ENABLE`; `test_ioc_contract` pins that order in the driver
file and the use of `OAMR_PLL1_FRACN` in `main.c`, and a Renode test watches the register writes.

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

25 MHz source, integer settings: the target ratio is 384 / 25, so an integer DIVN needs DIVM to be a multiple of
25. The exhaustive search in `test_clock_config.c` (every DIVM 1 to 63, DIVN 4 to 512, DIVP 1 or even, DIVQ 1 to 128,
with the RM0468 limits) finds exactly two integer settings that give 192 MHz and 48 MHz: DIVM 25, DIVN 384, DIVP 2,
DIVQ 8 (VCO 384 MHz), and DIVM 25, DIVN 192, DIVP 1, DIVQ 4 (VCO 192 MHz, the bottom edge of the wide range).
**Both put 1 MHz at the PLL input.** RM0468 allows that (PLL1RGE 00), but DS13313 Table 39 states a PLL input clock of
2 to 16 MHz, so the PLL is not characterised there. That is why X3 uses the fractional divider.

Fractional settings: with a whole-hertz PLL input of 2 to 16 MHz and the nearest FRACN, exactly five settings put the
VCO within 1 ppm of 384 MHz (found by the same test file):

| DIVM | ref1_ck | DIVN | FRACN | VCO error | note |
|---|---|---|---|---|---|
| **2** | **12.5 MHz (PLL1RGE 11)** | **30** | **5898** | **-0.96 ppm** | **selected: the only one with an input of 8 MHz or more** |
| 4 | 6.25 MHz (PLL1RGE 10) | 61 | 3604 | -0.96 ppm | |
| 5 | 5 MHz (PLL1RGE 10) | 76 | 6554 | +0.64 ppm | first proposed in platform-fw issue #67; input below 8 MHz |
| 8 | 3.125 MHz (PLL1RGE 01) | 122 | 7209 | +0.04 ppm | |
| 10 | 2.5 MHz (PLL1RGE 01) | 153 | 4915 | -0.16 ppm | |

DIVM 3 (8.333 MHz, DIVN 46, FRACN 655, about -0.95 ppm) also works but its input is not a whole number of hertz, which the
header does not accept; it is exercised as arithmetic only (`test_fractional_alternative_with_divm_3`).

**Data sheet condition.** DS13313 Rev 5 Table 39 (page 118) gives the lock time of the sigma-delta mode for a PLL input of
8 MHz or more only (25 / 65 / 170 us; 15 / 50 / 150 us in normal mode): the 12.5 MHz input meets it, and a static assert keeps
every fractional setting inside it. The cycle-to-cycle jitter is specified for integer mode only (note 4) and the
sigma-delta long-term jitter at a 16 MHz input, so jitter in fractional mode is not guaranteed by the data sheet:
TODO(Evans) to measure on the bench (first power-up item on the HSE and PLL). The HAL waits up to 2 ms for the PLL to be ready.

## What is checked, and what is not

- Host tests (`tests/host/base_io/test_clock_config.c`, built once per source, with ASan and UBSan): the numbers of
  each source (nominal and actual, X3 VCO 383 999 633 Hz and 955 ppb), equal nominal downstream clocks, rejected
  illegal settings (including FRACN of 8192), the exhaustive integer search, the fractional search, the DIVM 3
  arithmetic; the header's own `_Static_assert`s run in both builds.
- `test_ioc_contract` compares the .ioc with the **default** source (PH0 as external clock source, DIVM1 2,
  DIVN1 96, VCO 384 MHz, FDCAN 48 MHz) and checks the HAL's PLL1 fraction order and that `main.c` passes `OAMR_PLL1_FRACN`.
- The Renode boot test (docs/guides/renode-h723.md) builds the HSE frequency of the platform from the same
  header, so a mismatch between the firmware's clock and the model's HSE shows up as a wrong HAL tick. **Renode 1.17.1
  ignores the fractional divider** (PLL1FRACEN and FRACN1 are tags and read back 0): for the X3 image the HAL and the model both
  compute 25 MHz / 2 x 30 / 2 = 187.5 MHz, 2.34 % below the real PLL. The X3 image's clock test therefore compares SystemCoreClock
  with a tolerance that the test **computes** from the board numbers (the smallest value that covers exactly that omission: model
  SystemCoreClock against `OAMR_SYSCLK_ACTUAL_HZ`; no value chosen by hand); the 8 MHz image keeps the exact check, and the
  tick-rate checks are exact for both. A hook test checks the order of the PLL1 register writes and the value written to
  RCC_PLL1FRACR (FRACN x 8). The X3 image on the 8 MHz platform still fails the clock test.
- **Not checked:** that a crystal oscillates, its start-up time and drive level on the real board, the PLL lock and jitter in
  fractional mode (jitter, the data sheet note above), and the effect of -0.96 ppm on the CAN bit timing. They need
  the hardware change and the first power-up session.

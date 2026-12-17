# H723 base controller: CubeMX checklist

CubeMX was **not** run for the Phase 1 branch. The .ioc was edited as text and the generated code
was kept consistent by hand. Open `boards/stm32/OpenAMRobot/OpenAMRobot.ioc` in CubeMX (the project
was made with 6.18.1 and FW_H7 V1.13.0), accept the migration if offered, regenerate, and compare
with this list. After a regeneration, `git diff` should show only the items in section 3; anything
else is a difference to understand before it is kept. Run the host tests afterwards:
`test_ioc_contract` reads the .ioc and `main.c` as text and fails when they and the config headers
disagree.

The vendor driver files in the tree are STM32H7 HAL v1.11.6 (the tag the tree already matched; the
IWDG and ADC drivers were added from it), while the project file names FW_H7 V1.13.0. A
regeneration that updates the drivers may change more files than listed here.

## 1. Expected settings

### IWDG1

| Key | Value | Note |
|---|---|---|
| `IWDG1.Prescaler` | `IWDG_PRESCALER_8` | one prescaler for the boot and run periods |
| `IWDG1.Reload` | `399` | the **run** value, 100 ms. The .ioc holds one setting only, so it holds the run value |
| window | 4095 (off) | |
| boot period | **not in the .ioc** | 500 ms, prescaler 8, reload 1999: `OAMR_IWDG_BOOT_TIMEOUT_MS` in `oamr_board_config.h` |
| function order | `MX_ADC1_Init` then `MX_IWDG1_Init`, last | `ProjectManager.functionlistsort` |

The watchdog is started by board code right after `HAL_Init()` (boot period) and switched to the run
period before the main loop; the generated `MX_IWDG1_Init` returns at once (USER CODE IWDG1_Init 0).
The option bytes must leave the IWDG in software mode (`IWDG1_HW` = 0).

### ADC1

| Key | Value |
|---|---|
| resolution | 12 bit (`ADC_RESOLUTION_12B`) |
| clock | synchronous, AHB clock / 4 (`ADC_CLOCK_SYNC_PCLK_DIV4`), 24 MHz |
| scan, conversions | scan enabled, 2 conversions, software start, single (not continuous), EOC after each conversion |
| rank 1 | channel 15, PA3 (`ADC1_INP15`), net A, sampling time 810.5 cycles, single-ended |
| rank 2 | channel 10, PC0 (`ADC1_INP10`), net M, sampling time 810.5 cycles, single-ended |
| other | no DMA, no oversampling, no offset, data right-aligned, overrun data preserved |
| pins | PA3 and PC0 analog, no pull. PB1 (A3) is a spare analog input: **not configured** |

CubeMX may offer the ADC123 name for PC0 and may name the signals differently; the pin table in
`oamr_board_pins.h` (and so `test_ioc_contract`) uses `ADC1_INP15` and `ADC1_INP10`.
The calibration call is in USER CODE ADC1_Init 2.

### GPIO and EXTI

| Pin | Label | Mode | Pull | Initial level | EXTI |
|---|---|---|---|---|---|
| PG0 | `CYCLE_OUT` | output push-pull | **pull-down** | low | none |
| PG1 | `MAKE_OUT` | output push-pull | **pull-down** | low | none |
| PD14 | `STOP_CH1_IN` | input, interrupt | **pull-up** | n/a | line 14, rising and falling |
| PD15 | `STOP_CH2_IN` | input, interrupt | **pull-up** | n/a | line 15, rising and falling |
| PF3 | `RESET_DIAG_IN` | input, interrupt | **pull-up** | n/a | line 3, rising and falling |
| PG12 | `IMU_INT1_IN` | input, interrupt | pull-up | n/a | line 12, rising and falling |
| PE2, PE3, PG2, PG3 | MB7060 triggers | output push-pull | none | low | none |
| PE11 | `IMU_CS` | output push-pull | none | **high** | none |

The pull-up on the three contact inputs is kept although the board has 1 kohm external pull-ups: it
is a free backup (an open NC contact still reads high if the external pull-up is lost). The pins are
named in `main.h` (`*_Pin`, `*_GPIO_Port`, `*_EXTI_IRQn`). Reserved and **not to be used**: PA9 to PA12,
PD10, PG7 (USB), PA13, PA14, PA15, PB3, PB4 (debug).

### NVIC

| Interrupt | Priority (preempt, sub) |
|---|---|
| `EXTI3_IRQn` (PF3) | 5, 0 |
| `EXTI15_10_IRQn` (PD14, PD15, PG12) | 5, 0 |
| `TIM8_UP_TIM13_IRQn`, FDCAN1/2/3 IT0, UART4/5/7/8, USART2/3/6 | 5, 0 (unchanged) |
| priority grouping | `NVIC_PRIORITYGROUP_4` |

### No DMA (step 2.1)

| Item | Expected |
|---|---|
| DMA1 / DMA2 / BDMA / MDMA | **not enabled** in the .ioc: no `DMA1.*` keys, no `Mcu.IP` entry for a DMA controller, no `NVIC.DMA1_Stream*` line, no `NVIC.ForceEnableDMAVector`, no `MX_DMA_Init` in `ProjectManager.functionlistsort` |
| USART2 and USART6 receive | no `USART2_RX.*` / `USART6_RX.*` DMA request keys (they were DMA1 streams 0 and 1, circular, before step 2.1) |
| generated code | no `hdma_usart2_rx`, `hdma_usart6_rx`, `MX_DMA_Init`, `DMA1_Stream0/1_IRQHandler`, `__HAL_LINKDMA` or `HAL_DMA_Init` for a UART |

A UART receive path in this firmware is the RXNE (RXFNE) interrupt into a ring buffer, never DMA and never the
IDLE flag. If a regeneration or a later edit in CubeMX offers or adds a DMA request for a UART ("Add" in
the DMA Settings tab, or a stream shown under a USART), remove it. `test_image_rules` fails if the .ioc or
the image sources contain a circular or double-buffer DMA mode, a half-transfer interrupt, a UART DMA call or
any use of the UART IDLE flag or the receive-to-idle HAL calls. The HAL DMA driver files stay in the build
(the UART handle type needs the DMA types).

### Timer and clocks

| Item | Expected |
|---|---|
| TIM13 | prescaler **95**, period 65535: 96 MHz / 96 = 1 MHz, wrap 65.536 ms. The only timer (no encoder timers) |
| PLL1, buses (the .ioc holds the **default** clock source) | HSE 8 MHz bypass (the ST-LINK MCO), PLL1 M2 N96 P2 Q8 R2, SYSCLK 192 MHz, HCLK 96 MHz, PCLK1 48 MHz, FDCAN kernel clock PLL1 Q 48 MHz. The 25 MHz crystal is a build option, see "HSE source" below |
| FDCAN | FDCAN1 prescaler 6, FDCAN2 prescaler 12, FDCAN3 prescaler 6, seg1 13, seg2 2 |

### Debug trace: SWO on PB3 (to enable)

For an SWO console, set SYS **Trace Asynchronous SW** so that PB3 becomes the trace pin. It is not
enabled now. The contract test lets the reserved debug pins carry only a signal whose name starts
with `DEBUG_`; if CubeMX names the SWO signal differently, change the test, not the pin.

### Ethernet: kept, not initialised

ETH stays in the .ioc (RMII mode and its pins). `MX_ETH_Init` stays in the generated sequence and the
generated function, and returns at once while `OAMR_ETH_ENABLE` is 0 (USER CODE ETH_Init 0). Nothing
starts the MAC.

### HSE source: the 25 MHz crystal X3 is a build option

The .ioc holds the default source: the 8 MHz MCO of the ST-LINK (PH0 as "External clock source",
`RCC.HSE_VALUE=8000000`, PLL1 M2 N96 P2 Q8). The 25 MHz option is selected at build time
(`OAMR_HSE_SOURCE`, preset `Release-X3`) and needs **no** .ioc change to build. Its numbers, the hardware
change (SB3 and SB4 on, C69 and C70 5.6 pF, SB45 off) and the PLL arithmetic are in
`docs/hardware/stm32h723/clock-source-x3.md`.

CubeMX **regenerates** `SystemClock_Config()` from the .ioc and `stm32h7xx_hal_conf.h` from its template, which
puts the literal default values back. After every regeneration:

1. In `SystemClock_Config()` the eight clock lines must read (names from `oamr_clock_config.h` and
   `board_clock_hal.h`): `HSEState = OAMR_HAL_HSE_STATE`, `PLLM = OAMR_PLL1_DIVM`, `PLLN = OAMR_PLL1_DIVN`,
   `PLLP = OAMR_PLL1_DIVP`, `PLLQ = OAMR_PLL1_DIVQ`, `PLLR = OAMR_PLL1_DIVR`, `PLLRGE = OAMR_HAL_PLL1_VCI_RANGE`,
   `PLLFRACN = OAMR_PLL1_FRACN`. CubeMX writes `RCC_HSE_BYPASS`, `2`, `96`, `2`, `8`, `2`,
   `RCC_PLL1VCIRANGE_2`, `0` there. `test_ioc_contract` fails if main.c does not use the macro names.
2. `main.c` keeps `#include "board_clock_hal.h"` in USER CODE Includes.
3. `stm32h7xx_hal_conf.h`: the `HSE_VALUE` block must again take its value from `oamr_clock_config.h`
   (`#include "../../Config/oamr_clock_config.h"` and `#define HSE_VALUE (OAMR_HSE_HZ)`). If CubeMX puts
   `8000000UL` back, the default build is unaffected (same value) but the `Release-X3` build stops at a
   `_Static_assert` in `board_clock_hal.h`.

**To switch to the 25 MHz crystal X3 in the .ioc** (when the owner decides to make it the default, or only to
see the numbers in CubeMX): in RCC set HSE to "Crystal/Ceramic Resonator" (PH0 and PH1 become RCC_OSC_IN and
RCC_OSC_OUT), set the HSE input frequency to 25 MHz (`RCC.HSE_VALUE=25000000`), then in the Clock
Configuration tab PLL1: source HSE, DIVM1 5, DIVN1 76, **FRACN1 6554** (fractional mode, platform-fw issue #67),
DIVP1 2, DIVQ1 8, DIVR1 2, input range 4 to 8 MHz (PLL1RGE 10), VCO wide range. Check that SYSCLK reads
192.000122 MHz (+0.64 ppm) and the FDCAN clock 48.00003 MHz; CubeMX shows rounded numbers. In the .ioc the fraction
is `RCC.PLLFRACN=6554`. The arithmetic, the data sheet caveat for fractional mode at a 5 MHz input and the DIVM 2
alternative are in `clock-source-x3.md`. The exact string that CubeMX writes for the crystal mode of PH0 was not
seen here and is not guessed. Then make X3 the default in
`oamr_clock_config.h` (`OAMR_HSE_SOURCE`) and update the expectations in `test_ioc_contract` (it reads the
default source: HSE bypass, DIVM1, DIVN1, FRACN, VCO, PH0 mode) in the same commit; the contract test compares the .ioc VCO
with the nominal 384 MHz, so it needs the .ioc value rounded the way CubeMX writes it. The ST-LINK MCO option then
needs SB45 on and X3 off again (UM2407 section 7.5.1). Do not change the .ioc before the owner has
decided (platform-fw issue #67).

## 2. Hand edits to compare after a regeneration

CubeMX keeps what is inside the USER CODE markers and rewrites the rest. "Generated" below means code
that CubeMX writes itself once the settings in section 1 are in the .ioc; compare it with the tree.

### Core/Src/main.c, USER CODE sections (kept by CubeMX; check they are all still there)

| Section | Content |
|---|---|
| Includes | `board_boot.h`, `board_clock.h`, `board_clock_hal.h`, `board_debug.h`, `board_loop.h`, `board_watchdog.h`, `oamr_board_config.h` |
| 1 (start of `main`) | `board_boot_capture_reset_cause()`, `board_boot_safe_outputs()` |
| Init (after `HAL_Init`) | `board_watchdog_freeze_in_debug()`, `board_watchdog_start_boot()` (else `Error_Handler`), `board_debug_mark_init_start()` |
| 2 | the pin-map exceptions (`HAL_GPIO_DeInit` of PA0, PC12, PF7, PE1, and PE1 as output), `board_clock_init()`, `board_loop_init()`, `board_debug_mark_init_end()`, `board_watchdog_switch_to_run()` (else `Error_Handler`) |
| 3 (main loop) | `board_loop_pass();` |
| ETH_Init 0 | `if (OAMR_ETH_ENABLE == 0U) { return; }` |
| IWDG1_Init 0 | `if (board_watchdog_is_started()) { return; }` |
| ADC1_Init 2 | `HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED)` |

### Core/Src/main.c, generated code to compare

| Item | What to check |
|---|---|
| `ADC_HandleTypeDef hadc1`, `MX_ADC1_Init` and its prototype | 12-bit, scan, two ranks (channel 15 rank 1, channel 10 rank 2), 810.5 cycles, `ADC_CLOCK_SYNC_PCLK_DIV4` |
| call order | `MX_UART5_Init`, `MX_ADC1_Init`, `MX_IWDG1_Init` |
| `MX_GPIO_Init` | the pull-down on PG0/PG1, `GPIO_MODE_IT_RISING_FALLING` with pull-up on PD14, PD15, PF3, PG12, the output-level write for PG0/PG1, and the two `HAL_NVIC_EnableIRQ` for EXTI3 and EXTI15_10 |
| `MX_IWDG1_Init` | prescaler 8, reload 399, window 4095 (the run values) |
| `SystemClock_Config` | the eight clock lines use the `OAMR_*` macro names (section 1, "HSE source"); everything else is CubeMX's: LDO supply, voltage scale 2, `RCC_PLLSOURCE_HSE`, `RCC_PLL1VCOWIDE`, HPRE /2, APB /2, `FLASH_LATENCY_1` |

### Carried from fw6 in the generated style, without USER CODE markers

`MX_TIM13_Init` (with `HAL_TIM_OC_Init` and `HAL_TIM_Base_Start`; prescaler 95) and
`MX_USART3_UART_Init`. A regeneration may rewrite them in CubeMX's own form; keep the behaviour (TIM13
started at 1 MHz; USART3 115200 8N1 on PD8/PD9).

### Other files

| File | Edit | Where |
|---|---|---|
| Core/Src/stm32h7xx_it.c | `EXTI3_IRQHandler` calls `HAL_GPIO_EXTI_IRQHandler(RESET_DIAG_IN_Pin)`; `EXTI15_10_IRQHandler` calls it once each for `STOP_CH1_IN_Pin`, `STOP_CH2_IN_Pin`, `IMU_INT1_IN_Pin` | after the FDCAN3 handler. CubeMX may generate the EXTI15_10 handler with one call; keep one call per pin |
| Core/Src/stm32h7xx_hal_msp.c | `HAL_ADC_MspInit` and `HAL_ADC_MspDeInit` (ADC12 clock, PA3 and PC0 analog) | before the ETH MSP |
| Core/Inc/main.h | the `*_Pin`, `*_GPIO_Port`, `*_EXTI_IRQn` defines for the new pins, `extern ADC_HandleTypeDef hadc1` | Private defines, and USER CODE EFP |
| Core/Inc/stm32h7xx_it.h | prototypes for the two EXTI handlers | |
| Core/Inc/stm32h7xx_hal_conf.h | `HAL_ADC_MODULE_ENABLED` and `HAL_IWDG_MODULE_ENABLED`; the `HSE_VALUE` block that includes `oamr_clock_config.h` | module list; oscillator values |
| cmake/stm32cubemx/CMakeLists.txt | `stm32h7xx_hal_adc.c`, `stm32h7xx_hal_adc_ex.c`, `stm32h7xx_hal_iwdg.c` | driver source list |
| Drivers/STM32H7xx_HAL_Driver | the ADC, ADC-ex, LL-ADC and IWDG driver files, from tag v1.11.6 | blob ids are in the commit messages |
| OpenAMRobot.ioc | hand-written: `IWDG1.*`, `ADC1.*` (including the `\#` escaped keys), the pin entries for PG0, PG1, PD14, PD15, PF3, PG12, PA3, PC0, the two NVIC lines, `Mcu.IP22`, `Mcu.Pin45..52`, `Mcu.IPNb`, `Mcu.PinsNb`, `TIM13.Prescaler`, the function order | compare after CubeMX saves the file |
| CMakeLists.txt, CMakePresets.json (board) | the board port sources and include paths (`App/Src/*.c`, the portable modules, `Config`); the `OAMR_HSE_SOURCE` cache variable and the `Release-X3` preset | not touched by CubeMX |

The board code under `App/` and the config headers under `Config/` are not generated and are not
touched by CubeMX.

## 3. What a clean regeneration may still change

- ordering and comments of the generated functions;
- the HAL driver version if CubeMX replaces the driver folder;
- how the EXTI handlers are written;
- key names and escaping in the ADC1 block of the .ioc;
- the ADC pin signal names (`ADC1_INP15` / `ADC123_INP10`).

Each of these is a reason to run the host tests, read the diff, and fix whichever side is wrong
(the .ioc, `main.c`, or the pin and config headers), never to loosen a test.

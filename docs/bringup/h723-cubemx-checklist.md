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
| scan, conversions | **scan disabled, 1 conversion**, software start, single (not continuous), EOC after each conversion (Architecture E removed the second channel) |
| rank 1 | channel 15, PA3 (`ADC1_INP15`), net A (the battery voltage), sampling time 810.5 cycles, single-ended |
| other | no DMA, no oversampling, no offset, data right-aligned, overrun data preserved |
| pins | PA3 analog, no pull. **PC0 is not configured** (reset state). PB1 (A3) is a spare analog input: **not configured** |

CubeMX may name the signal differently; the pin table in `oamr_board_pins.h` (and so `test_ioc_contract`) uses `ADC1_INP15`.
A regeneration that offers "Add channel", "Scan Conversion Mode" or a continuous or DMA mode: leave them off. `test_image_rules` fails if the .ioc or the sources make the ADC continuous, scanned, oversampled or DMA-driven.
The calibration call is in USER CODE ADC1_Init 2.

### GPIO and EXTI

| Pin | Label | Mode | Pull | Initial level | EXTI |
|---|---|---|---|---|---|
| PG0 | `RESERVED_OUT_PG0` | output push-pull | **pull-down** | low | none |
| PG1 | `RESERVED_OUT_PG1` | output push-pull | **pull-down** | low | none |
| PG12 | `IMU_INT1_IN` | input, interrupt | pull-up | n/a | line 12, rising and falling |
| PC8 | `Y32_IN` | input, interrupt | **pull-up** (`GPIO_PULLUP`; the backup of the external 10 kohm of the optocoupler front end, PC8 low = contacts closed; `OAMR_Y32_PULL` follows `OAMR_Y32_CONTACTS_CLOSED_LEVEL`) | n/a | line 8, rising and falling |
| PD14, PD15 | (none) | `UART9_RX`, `UART9_TX`, AF11, no pull | none | n/a | none |
| PE2, PE3, PG2, PG3 | MB7060 triggers | output push-pull | none | low | none |
| PE11 | `IMU_CS` | output push-pull | none | **high** | none |

PF3 and PC0 (the RESET contact input and the M divider input of the earlier design) are **not configured**: no
`PF3.*` or `PC0.*` keys, no `GPXTI3` or `ADC1_INP10` signal; PD14 and PD15 (the E-stop inputs of the earlier design)
are now UART9 pins only: no `GPXTI14` or `GPXTI15` signal, no label, no EXTI mode. If CubeMX shows any of these with a
label or an EXTI mode, remove it. The pins are named in `main.h`
(`*_Pin`, `*_GPIO_Port`, `*_EXTI_IRQn`). Reserved and **not to be used**: PA9 to PA12, PD10, PG7 (USB), PA13, PA14,
PA15, PB3, PB4 (debug).

### NVIC

| Interrupt | Priority (preempt, sub) |
|---|---|
| `EXTI15_10_IRQn` (PG12) | 5, 0 (`EXTI3_IRQn` is gone with PF3) |
| `EXTI9_5_IRQn` (PC8, Y32) | 5, 0 |
| `TIM8_UP_TIM13_IRQn`, FDCAN1/2/3 IT0, UART4/5/7/8/9, USART2/3/6 | 5, 0 (unchanged; UART9 is new) |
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
Configuration tab PLL1: source HSE, DIVM1 2, DIVN1 30, **FRACN1 5898** (fractional mode),
DIVP1 2, DIVQ1 8, DIVR1 2, input range 8 to 16 MHz (PLL1RGE 11), VCO wide range. Check that SYSCLK reads
191.999816 MHz (-0.96 ppm) and the FDCAN clock 47.999954 MHz; CubeMX shows rounded numbers. In the .ioc the fraction
is `RCC.PLLFRACN=5898`. The arithmetic and the data sheet condition for fractional mode (input of 8 MHz or more) are in
`clock-source-x3.md`. The exact string that CubeMX writes for the crystal mode of PH0 was not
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
| Init (after `HAL_Init`) | `board_watchdog_configure_debug_halt()`, `board_watchdog_start_boot()` (else `Error_Handler`), `board_debug_mark_init_start()` |
| 2 | the pin-map exceptions (`HAL_GPIO_DeInit` of PA0, PC12, PF7, PE1, and PE1 as output), `board_clock_init()`, `board_loop_init()`, `board_debug_mark_init_end()`, `board_watchdog_switch_to_run()` (else `Error_Handler`) |
| 3 (main loop) | `board_loop_pass();` |
| ETH_Init 0 | `if (OAMR_ETH_ENABLE == 0U) { return; }` |
| IWDG1_Init 0 | `if (board_watchdog_is_started()) { return; }` |
| ADC1_Init 2 | `HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED)` |

### Core/Src/main.c, generated code to compare

| Item | What to check |
|---|---|
| `ADC_HandleTypeDef hadc1`, `MX_ADC1_Init` and its prototype | 12-bit, scan disabled, one conversion (channel 15 rank 1), 810.5 cycles, `ADC_CLOCK_SYNC_PCLK_DIV4` |
| call order | `MX_UART5_Init`, `MX_UART9_Init`, `MX_ADC1_Init`, `MX_IWDG1_Init` |
| `UART_HandleTypeDef huart9`, `MX_UART9_Init` and its prototype | UART9 asynchronous, 115200 8N1, TX and RX, no flow control, FIFO thresholds as the other UARTs, no DMA; the baud equals `OAMR_MICROROS_UART_BAUD` (`test_ioc_contract` checks it) |
| `MX_GPIO_Init` | the pull-down on PG0/PG1 (labels `RESERVED_OUT_PG0`, `RESERVED_OUT_PG1`), `GPIO_MODE_IT_RISING_FALLING` with pull-up on PG12 and **pull-up on PC8** (`Y32_IN`, the opto front end), the output-level write for PG0/PG1, and `HAL_NVIC_EnableIRQ` for EXTI15_10 and EXTI9_5 only |
| `MX_IWDG1_Init` | prescaler 8, reload 399, window 4095 (the run values) |
| `SystemClock_Config` | the eight clock lines use the `OAMR_*` macro names (section 1, "HSE source"); everything else is CubeMX's: LDO supply, voltage scale 2, `RCC_PLLSOURCE_HSE`, `RCC_PLL1VCOWIDE`, HPRE /2, APB /2, `FLASH_LATENCY_1` |

### Carried from fw6 in the generated style, without USER CODE markers

`MX_TIM13_Init` (with `HAL_TIM_OC_Init` and `HAL_TIM_Base_Start`; prescaler 95) and
`MX_USART3_UART_Init`. A regeneration may rewrite them in CubeMX's own form; keep the behaviour (TIM13
started at 1 MHz; USART3 115200 8N1 on PD8/PD9).

### Other files

| File | Edit | Where |
|---|---|---|
| Core/Src/stm32h7xx_it.c | `EXTI15_10_IRQHandler` calls `HAL_GPIO_EXTI_IRQHandler(IMU_INT1_IN_Pin)`; `EXTI9_5_IRQHandler` calls `HAL_GPIO_EXTI_IRQHandler(Y32_IN_Pin)`; there is no `EXTI3_IRQHandler` | after the FDCAN3 handler. CubeMX may generate the EXTI handlers with one call each; keep one call per pin |
| Core/Src/stm32h7xx_hal_msp.c | `HAL_ADC_MspInit` and `HAL_ADC_MspDeInit` (ADC12 clock, PA3 analog) | before the ETH MSP |
| Core/Src/stm32h7xx_hal_msp.c | the `UART9` branch of `HAL_UART_MspInit` / `HAL_UART_MspDeInit`: `RCC_PERIPHCLK_UART9` with `RCC_USART16910CLKSOURCE_D2PCLK2`, `__HAL_RCC_UART9_CLK_ENABLE`, GPIOD clock, PD14 and PD15 `GPIO_AF11_UART9` no pull, `HAL_NVIC_SetPriority(UART9_IRQn, 5, 0)` | generated by CubeMX once UART9 is in the .ioc; compare |
| Core/Inc/main.h | the `*_Pin`, `*_GPIO_Port`, `*_EXTI_IRQn` defines for the new pins, `extern ADC_HandleTypeDef hadc1` | Private defines, and USER CODE EFP |
| Core/Inc/stm32h7xx_it.h | the prototypes of the EXTI15_10, EXTI9_5 and UART9 handlers | |
| Core/Src/stm32h7xx_it.c | `USART3_IRQHandler` and `UART9_IRQHandler` call `board_transport_uart_irq()` **only if their UART is the selected one** (`#if OAMR_MICROROS_UART == OAMR_MICROROS_UART_BENCH` / `_ROBOT`) and `HAL_UART_IRQHandler(&huart3)` / `(&huart9)` otherwise; `#include "board_transport.h"` and `#include "oamr_board_config.h"` in USER CODE Includes | USART3 and UART9 handlers; includes |
| Core/Inc/stm32h7xx_hal_conf.h | `HAL_ADC_MODULE_ENABLED` and `HAL_IWDG_MODULE_ENABLED`; the `HSE_VALUE` block that includes `oamr_clock_config.h` | module list; oscillator values |
| cmake/stm32cubemx/CMakeLists.txt | `stm32h7xx_hal_adc.c`, `stm32h7xx_hal_adc_ex.c`, `stm32h7xx_hal_iwdg.c` | driver source list |
| Drivers/STM32H7xx_HAL_Driver | the ADC, ADC-ex, LL-ADC and IWDG driver files, from tag v1.11.6 | blob ids are in the commit messages |
| OpenAMRobot.ioc | hand-written: `IWDG1.*`, `ADC1.*` (including the `\#` escaped keys), the pin entries for PG0, PG1, PG12, PC8 (`Y32_IN`, `GPIO_NOPULL`), PD14, PD15 (`UART9_RX`, `UART9_TX`) and PA3, the `NVIC.EXTI15_10_IRQn`, `NVIC.EXTI9_5_IRQn` and `NVIC.UART9_IRQn` lines, `UART9.*` (`BaudRate`, `Mode`, `VirtualMode-Asynchronous`), `Mcu.IP21`, `Mcu.IP22`, `Mcu.Pin45..51`, `Mcu.IPNb`, `Mcu.PinsNb`, `TIM13.Prescaler`, the function order (`MX_UART9_Init` before `MX_ADC1_Init`) | compare after CubeMX saves the file |
| CMakeLists.txt, CMakePresets.json (board) | the board port sources and include paths (`App/Src/*.c`, the portable modules, `Config`); the `OAMR_HSE_SOURCE` and `OAMR_MICROROS_UART` cache variables and the `Release-X3` and `Release-Robot` presets | not touched by CubeMX |
| Core/Src/syscalls.c | not edited: the generated weak `_read` and `_write` stay. The board's strong versions in `App/Src/board_stdio.c` (listed in the board `CMakeLists.txt`, twice: sources and the warnings-as-errors list) replace them. If a regeneration changes `syscalls.c`, nothing needs redoing; if `board_stdio.c` is dropped from the build, `test_stdio_has_no_absent_hook_path` fails | (independent firmware audit, 18 Dec, H7) |
| Core/Src/system_stm32h7xx.c | `ExitRun0Mode` is replaced by a **naked assembly function** (LDO select, bounded read of PWR_CSR1, SYSRESETREQ on timeout, the failed waits counted in RTC_BKP0R and a park after 3; no stack use in any build), with `_Static_assert`s for the register addresses it hard-codes and an `#error` for any other supply configuration; the include of `oamr_early_boot.h` and `<stddef.h>` come with it. This file has no USER CODE sections: **a regeneration or a copy from the Cube package restores the unbounded C wait** (independent firmware audit, 18 Dec H4, and 19 Dec spot-check). After any regeneration check that `grep 'while ((PWR->CSR1' Core/Src/system_stm32h7xx.c` finds nothing and run `tools/ci/check_early_boot.py` on the Debug and Release images; `test_ioc_contract` and the workflow fail if the stackless path is lost | `ExitRun0Mode` |
| CMakeLists.txt (board) | `target_include_directories(STM32_Drivers PRIVATE Config)`, so that the vendor object library finds `oamr_early_boot.h` | after `set(OAMR_REPO_ROOT ...)` |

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

## 4. Items added in Phase 2, step 2.1

| Item | Where in this list |
|---|---|
| X3 clock: DIVM1 2, DIVN1 30, FRACN1 5898, input range 8 to 16 MHz | section 1, "HSE source" |
| No DMA, no UART IDLE | section 1, "No DMA (step 2.1)" |
| Architecture E: PD14, PD15, PF3 and PC0 removed, PG0 and PG1 labels `RESERVED_OUT_PG0`/`RESERVED_OUT_PG1`, ADC1 with one conversion (scan disabled), `EXTI3_IRQn` removed | section 1, "ADC1" and "GPIO and EXTI" |
| USART3 (micro-ROS UART) receive interrupt: `stm32h7xx_it.c` `USART3_IRQHandler` calls `board_transport_uart_irq()` (CubeMX regenerates `HAL_UART_IRQHandler(&huart3)`: put the call back; the RXNE and error interrupts are enabled by `board_transport_init()`, not by CubeMX). Keep FIFO mode disabled (`HAL_UARTEx_DisableFifoMode`) and NVIC `USART3_IRQn` 5, 0 | section 2, "Other files" |
| `#include "board_transport.h"` in the USER CODE Includes of `stm32h7xx_it.c`; `App/Src/board_transport.c`, `firmware/transport/src/*.c` in the board CMakeLists | section 2 |
| The sensor UARTs have no receive path: do not enable their NVIC interrupts for RX or add a DMA request | section 1, "No DMA" |

## 5. Items added after step 2.1 (UART9, Y32, X3 M2/N30/FRACN5898)

| Item | Where in this list |
|---|---|
| X3 clock: DIVM1 2, DIVN1 30, FRACN1 **5898** (VCO 383 999 633 Hz, -0.96 ppm), input range 8 to 16 MHz (the setting first named in platform-fw issue #67, 5 / 76 / 6554, had a 5 MHz input, below the 8 MHz of the sigma-delta lock-time condition, DS13313 Table 39) | section 1, "HSE source" |
| UART9 enabled in CubeMX: asynchronous, PD14 RX and PD15 TX on AF11, 115200 8N1, **no flow control, no DMA**, NVIC `UART9_IRQn` 5, 0; `MX_UART9_Init` called before `MX_ADC1_Init` | section 1, "GPIO and EXTI", "NVIC", section 2 |
| PC8 as `Y32_IN`: GPIO input with external interrupt on both edges, **internal pull-up** (optocoupler front end), NVIC `EXTI9_5_IRQn` 5, 0 | section 1, "GPIO and EXTI", "NVIC" |
| `UART9_IRQHandler` and `USART3_IRQHandler`: `board_transport_uart_irq()` only for the selected UART (`OAMR_MICROROS_UART`), `HAL_UART_IRQHandler` for the other; `EXTI9_5_IRQHandler` with one call for PC8; `#include "oamr_board_config.h"` in USER CODE Includes | section 2, "Other files" |
| Board CMakeLists/presets: `OAMR_MICROROS_UART` cache variable (empty, BENCH or ROBOT) and `Release-Robot` | section 2, "Other files" |
| The micro-ROS baud is a build setting (CMake cache variable `OAMR_MICROROS_UART_BAUD`, default 115200, presets `Release-Robot` and `Release-Robot-921600`): the generated `MX_USART3_UART_Init` and `MX_UART9_Init` and the .ioc keep 115200 (`OAMR_MICROROS_UART_BAUD_DEFAULT`); `board_transport_init()` writes `USART_BRR` when the build asks for another rate. A regeneration must not change the rate | section 2, "Other files" |

## 6. Items added in Phase 2, step 2.2 part A (the ZLAC8015D on FDCAN1)

| Item | Where in this list |
|---|---|
| FDCAN1 is started by `board_can1_start()` (called from `board_drive_init()` in `board_loop_init()`), **not** by `main.c`: a regeneration must not add `HAL_FDCAN_Start`, `HAL_FDCAN_ConfigFilter` or `HAL_FDCAN_ActivateNotification` for FDCAN1 to `main.c` (the contract test forbids `HAL_FDCAN_Start` there); the generated FDCAN1 settings are unchanged (prescaler 6, one standard filter, 16 receive FIFO 0 elements, 4 transmit FIFO elements: `tools/ci/check_fdcan_config.py`) | section 1 |
| `FDCAN1_IT0_IRQn` stays enabled at 5, 0 (the receive interrupt of `board_can.c`); `FDCAN1_IT0_IRQHandler` calls `HAL_FDCAN_IRQHandler(&hfdcan1)`, which calls the strong `HAL_FDCAN_RxFifo0Callback` of `App/Src/board_can.c` | section 1, "NVIC" |
| Do not enable `USE_HAL_FDCAN_REGISTER_CALLBACKS`: the receive callback is the weak-symbol override | section 2, "Other files" |
| FDCAN2 is started since step 2.3 (section 7). FDCAN3 is started in Phase 3, see section 9 | section 1 |

## 7. Items added in Phase 2, step 2.3 (the Daly BMS on FDCAN2)

No change to the .ioc, to `main.c` or to any generated file in this step: FDCAN2 was already configured for it (250 kbit/s, one extended filter, 16 receive FIFO 0 elements, 8 transmit FIFO elements).

| Item | Where in this list |
|---|---|
| FDCAN2 is started by `board_can2_start()` (called from `board_bms_init()` in `board_loop_init()`), **not** by `main.c`: a regeneration must not add `HAL_FDCAN_Start`, `HAL_FDCAN_ConfigFilter` or `HAL_FDCAN_ActivateNotification` for FDCAN2 to `main.c` (the contract test forbids `HAL_FDCAN_Start` there). The generated FDCAN2 settings must stay: nominal prescaler 12, segments 13 and 2, **ExtFiltersNbr 1, StdFiltersNbr 0**, RxFifo0ElmtsNbr 16, TxFifoQueueElmtsNbr 8, message RAM offset 512 (`tools/ci/check_fdcan_config.py` checks the layout against FDCAN1 and FDCAN3) | section 1 |
| `FDCAN2_IT0_IRQn` stays enabled at 5, 0; `FDCAN2_IT0_IRQHandler` calls `HAL_FDCAN_IRQHandler(&hfdcan2)`, which calls the one strong `HAL_FDCAN_RxFifo0Callback` of `App/Src/board_can.c`; that function forwards FDCAN2 to `board_can2_rx_fifo0_irq()` (`App/Src/board_can2.c`). Do not enable `USE_HAL_FDCAN_REGISTER_CALLBACKS` | section 1, "NVIC", section 2 |
| Board CMakeLists: `App/Src/board_bms.c`, `App/Src/board_can2.c`, `firmware/bms_daly/src/bms_daly.c`, `firmware/battery_monitor/src/battery_fw6.c` and the include path `firmware/bms_daly/include`; the CMake cache variables `OAMR_BMS_BOARD_NUMBER`, `OAMR_BMS_POLL_PERIOD_MS`, `OAMR_BMS_STALE_PERIODS`, `OAMR_FW6_LOW_BATTERY_MV` (refused below 22400) and `OAMR_FW6_HYSTERESIS_MV` | not touched by CubeMX |
| `Config/oamr_bms_config.h` and the files under `App/` are not generated and are not touched by CubeMX | |

## 8. Items added in Phase 2, step 2.4 (the micro-ROS client)

| # | Item | Where |
|---|---|---|
| 8.1 | The linker script `STM32H723xG_flash.ld` has a `.noinit (NOLOAD)` section after `.bss` in DTCMRAM (`*(.noinit .noinit.*)`), for the boot counter of `board_base_status.c`. CubeMX regenerates the script without it: put it back (the boot identity would otherwise be the power-up hash after every reset, and the build would still link) | section 5 of micro-ros-status.md |
| 8.2 | `_Min_Heap_Size` is 0x8000 in the linker script and `ProjectManager.HeapSize=0x8000` in the `.ioc` (they were 0x200): the micro-ROS client allocates its session from the newlib heap. A regeneration that restores 0x200 does not break the link but leaves the check out | same |
| 8.3 | `USART3_IRQn` and `UART9_IRQn` stay enabled (NVIC); the handlers call `board_transport_uart_irq()`, which now also feeds the transmit register from a ring (TXE interrupt). A regeneration must not add a transmit callback or DMA for these UARTs | section 1 "NVIC" |

## 9. Items added in integration step 2 (the audit fixes of 18 Dec)

| # | Item | Where |
|---|---|---|
| 9.1 | The receive interrupts of FDCAN1 and FDCAN2 no longer call `HAL_FDCAN_GetRxMessage`: they take the element with `board_fdcan_rx_fifo0_pop()` (`App/Src/board_fdcan_rx.c`, finding H6), which reads `hfdcan->msgRam.RxFIFO0SA`, `hfdcan->Init.RxFifo0ElmtSize` and the `RXF0S`, `RXF0C` and `RXF0A` registers. A regeneration must keep `RxFifo0ElmtSize = FDCAN_DATA_BYTES_8` and the classic frame format (the decoder checks the configured element size, so a change is caught, not silently followed). | `Core/Src/main.c`, `.ioc` FDCAN1/FDCAN2 |
| 9.2 | The transmit FIFO of FDCAN1 has **8** elements (`TxFifoQueueElmtsNbr = 8`, FIFO mode, no transmit events, `TxBuffersNbr = 0`; it had 4 until round 5): `OAMR_CAN1_TX_FIFO_ELEMENTS` in `oamr_drive_config.h`, the reserve for the stop traffic (`OAMR_CAN1_TX_RESERVE_TARGET` 6, `_OTHER` 3 = `OAMR_CAN1_TX_STOP_FRAMES`), `tools/ci/check_fdcan_config.py` (the message RAM: FDCAN1 words 0 to 97) and the host test `test_can_tx_capacity` assume it (the audit of 19 Dec, "TX capacity"). A regeneration that changes the number of elements must change those too. A transmit event FIFO with timestamps is **not** used and not needed (the fence of `board_can.c` orders the transmission against the receive stamps). | `Core/Src/main.c`, `.ioc` FDCAN1 |
| 9.3 | `board_can1_start()` and `board_can2_start()` refuse to start unless `RXF0C.F0OM` is 0 (receive FIFO 0 in blocking mode): a regeneration must not select the overwrite mode (the pop helper is qualified for blocking only). | `Core/Src/main.c`, `.ioc` FDCAN1 and FDCAN2, `board_can.c`, `board_can2.c` |

## 10. Items added in Phase 3 (the CTL-017 lift link on FDCAN3, lane H)

| Item | Where in this list |
|---|---|
| FDCAN3 is started by `board_can3_start()` (called from `board_lift_init()` in `board_loop_init()`), **not** by `main.c`: a regeneration must not add `HAL_FDCAN_Start`, `HAL_FDCAN_ConfigFilter` or `HAL_FDCAN_ActivateNotification` for FDCAN3 to `main.c`; **the .ioc is unchanged by Phase 3**: FDCAN3 keeps its settings (prescaler 6, 500 kbit/s, one standard filter, 16 receive FIFO 0 elements, 4 transmit FIFO elements, message RAM offset 1024: `tools/ci/check_fdcan_config.py`) | section 1 |
| `FDCAN3_IT0_IRQn` stays enabled at 5, 0 and `FDCAN3_IT0_IRQHandler` calls `HAL_FDCAN_IRQHandler(&hfdcan3)`, which calls the strong `HAL_FDCAN_RxFifo0Callback` of `App/Src/board_can.c`; that callback has one extra branch for `hfdcan3` that calls `board_can3_rx_fifo0()` (`App/Src/board_can3.c`). A regeneration does not touch `board_can.c` | section 1, "NVIC" |
| Do not enable `USE_HAL_FDCAN_REGISTER_CALLBACKS` (still the weak-symbol override, one callback for two buses) | section 2, "Other files" |
| The GPIO of FDCAN3 (PD12 RX, PD13 TX, AF9) is unchanged; no Phase 3 pin | section 1 |

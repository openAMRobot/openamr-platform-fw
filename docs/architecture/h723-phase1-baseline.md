# H723 base controller: Phase 1 baseline

Branch `feat/h723-base-port`, based on the draft PR #95 head `64b5848`. This phase gives the
NUCLEO-H723ZG a board port that starts safely, reports why it started, keeps a wrap-safe
64-bit clock and supervises its own main loop. It does not start CAN, Ethernet, any UART or
the drive. The new pin proposal is separate: [phase1-pin-proposal](../hardware/stm32h723/phase1-pin-proposal.md).

## 1. Layers (I8 rule)

| Layer | Where | Rule |
|---|---|---|
| Core | `firmware/drive_core`, `firmware/common`, `firmware/drive` (the one core of PR #95) | **Not changed by this branch.** Portable C11, no HAL, no tick, no stack. |
| Portable base I/O modules | `firmware/timebase`, `firmware/safety_io`, `firmware/battery_monitor` | New. They include only each other and `firmware/common/include/oamr/status.h`. The board hands them raw values or function pointers. |
| Board port | `boards/stm32/OpenAMRobot/App` (`board_boot`, `board_clock`, `board_watchdog`, `stm32h7_reset_flags`) and the generated `Core/` | Clocks, GPIO, IWDG, TIM13. The only code that touches registers. |
| Board configuration | `boards/stm32/OpenAMRobot/Config/oamr_board_config.h`, `oamr_board_pins.h` | Pins, scaling, thresholds, timeouts. Plain C, no HAL include. |
| Tests | `tests/host/base_io` (ASan + UBSan), `tools/ci` | Host tests plus the .ioc contract test. |

Swap test: changing the board changes `boards/` and the config headers; changing a sensor
divider changes one constant in `oamr_board_config.h`. No file under `firmware/` names a
board, pin, timer or peripheral.

## 2. What the image does

1. `main()` records the reset cause (RCC_RSR read once, then RMVF), then applies the output
   table, before `HAL_Init()`.
2. The generated init runs: clock tree, GPIO, DMA1, TIM13 (started), FDCAN1/2/3 (configured,
   not started), SPI4, UARTs, USART3, Ethernet MAC (configured, not started), then IWDG1.
3. The main loop samples the clock and refreshes the IWDG. Nothing else runs.

Outputs at boot (all inactive): MB7060 triggers PE2, PE3, PG2, PG3 low; IMU chip select PE11 high;
LD2 (PE1) low. Each gets its level in the data register first and becomes a push-pull output
only afterwards. Until step 1 the pins are not driven (analog reset state, RM0468 section
11.3.1). TODO(Evans): any load that must be off during that interval, and during an IWDG
reset, needs an external pull or a defaulting driver; see the pin proposal for CYCLE and MAKE.

## 3. Board numbers and arithmetic

HSE is the 8 MHz MCO of the on-board ST-LINK in bypass mode (UM2407 section 7.5.1). PLL1:
8 MHz / 2 x 96 = 384 MHz VCO; P = /2 gives SYSCLK 192 MHz; HCLK = SYSCLK / 2 = 96 MHz; PCLK1 =
48 MHz; PLL1 Q = /8 = 48 MHz.

**FDCAN** kernel clock is PLL1 Q, 48 MHz (`HAL_FDCAN_MspInit` selects `RCC_FDCANCLKSOURCE_PLL`;
`RCC.FDCANFreq_Value=48000000` in the .ioc). Bit rate = kernel / (prescaler x (1 + seg1 + seg2)):

| Bus | Prescaler | Time quantum | Seg1 / Seg2 | Bit | Rate | Device |
|---|---|---|---|---|---|---|
| FDCAN1 | 6 | 48 MHz / 6 = 8 MHz = 125 ns | 13 / 2 (16 tq) | 2 us | **500 kbit/s** | ZLAC8015D |
| FDCAN2 | 12 | 48 MHz / 12 = 4 MHz = 250 ns | 13 / 2 (16 tq) | 4 us | **250 kbit/s** | Daly BMS |
| FDCAN3 | 6 | 8 MHz = 125 ns | 13 / 2 (16 tq) | 2 us | **500 kbit/s** | CTL-017 lift node |

Sample point (1 + 13) / 16 = 87.5 % on all three. These values are compile-time asserted in
`oamr_board_config.h` and compared with the .ioc and `main.c` by `test_ioc_contract`.
Two things the arithmetic does not settle: the ST-LINK MCO accuracy is not given in UM2407
(measure it), and the register FDCAN_CCU_CCFG has a printed reset value (0x00000004) that
does not show the "bypass calibration" bit its own description calls the default
(RM0468 section 61.7.2): read it back once on hardware.

**TIM13** (16 bit) sits on APB1. D2PPRE1 is /2 and TIMPRE is 0, so its kernel clock is
2 x PCLK1 = 96 MHz (RM0468 Rev 3 section 8.5.6, Table 53, page 332). Prescaler 47 gives
96 MHz / 48 = **2 MHz**, one count = 0.5 us, and the counter wraps every 32.768 ms.
The `fw6/integration-ab` comments and `mb7060_sensor_now_us()` assume 1 MHz and a 65.5 ms
wrap; that is wrong by a factor of two for this clock tree (see section 7).

**Clock.** `oamr_tick_clock` extends TIM13 to 64-bit microseconds with the 1 ms HAL tick as the
reference that counts wraps, so a stall of any length up to 2^31 ms is exact. A disagreement
larger than 2 ms, a reference that moves backwards, or a counter that resets is reported
(`RESYNCED` or `BACKWARDS`) and bumps an epoch; the returned time never decreases and is
never 0. Callers store the epoch with a timestamp and treat a different epoch as "reset".
The consumer-side check in `firmware/common` (`oamr_time_validator_t`, `oamr_freshness_check`)
is unchanged.

**IWDG1.** Prescaler 32, reload 499, window off. LSI 32 kHz typical, 29.4 to 33.6 kHz over
-40..125 C (DS13313 Table 38). Timeout = 32 x 500 / f_LSI = 500 ms nominal, 476 ms shortest,
544 ms longest. The counter is frozen while a debugger halts the core
(`DBGMCU_APB4FZ1.IWDG1`, RM0468 page 3233, set in `board_watchdog_freeze_in_debug`). It is
started by the generated `MX_IWDG1_Init` after all other init and refreshed only in the main
loop in thread mode (an interrupt that calls `board_watchdog_refresh` is counted and ignored).
The IWDG must be in software mode (option byte IWDG1_HW = 0). TODO(Evans): the 500 ms default
is a conservative placeholder: it is above the planned 200 ms command watchdog (so that
acts first), 25 times a 20 ms loop, and the shortest value is at least twice the 100 ms stall
budget `OAMR_MAIN_LOOP_STALL_BUDGET_MS`. Measure the worst main-loop stall on the full image
before relying on it. Every output is released at an IWDG reset, which is why the number
is not long.

**Reset cause.** RCC_RSR bits are cumulative and reset only by power-on reset, and several are
set together (an IWDG1 timeout also sets PINRSTF; a power-on reset also sets PINRSTF and
BORRSTF; RM0468 Table 52). The decoder picks the most specific: IWDG1, WWDG1, low-power
security, software, power-on, brown-out, pin. The portable interface is
`oamr_reset_record_capture`.

**Voltage sense.** See the pin proposal, section 5. `oamr_adc_divider` converts codes to
millivolts and back from the board constants (47 kohm, 3.9 kohm, 3.3 V, 16 bit).

## 4. Debug and transport

micro-ROS runs on USART3 through the ST-LINK VCP (PD8/PD9, 115200 baud in the .ioc); this
phase configures USART3 and sends nothing on it. The debug console belongs on SWO or RTT, not
USART3. SWO is PB3 (SB32); the .ioc enables SWD only, so the SWO trace pin is not configured yet
(see section 6). Ethernet stays in the .ioc and is not started.

## 5. Files carried over from `fw6/integration-ab` (27ca0e6)

Source commit of the .ioc change: `fcdd88e`. "Copied" means byte-identical to the fw6 blob.

| File | fw6 blob | Action |
|---|---|---|
| `boards/stm32/OpenAMRobot/OpenAMRobot.ioc` | `a6e371eb9ac89f3d58d995b0f18b6fc66164bc50` | Copied; then IWDG1 added as text (section 6) |
| `Core/Inc/main.h` | `12c0eff4ff` | Copied |
| `Core/Inc/stm32h7xx_hal_conf.h` | `c9b4c89d57` | Copied; `HAL_IWDG_MODULE_ENABLED` then enabled |
| `Core/Inc/stm32h7xx_it.h` | `5817bac5f5` | Copied |
| `Core/Src/stm32h7xx_hal_msp.c` | `da05aab653` | Copied |
| `Core/Src/main.c` | `ea346dffe3` | Derived: generated MX_* init kept, application calls and includes removed, two comments corrected, board hooks added |
| `Core/Src/stm32h7xx_it.c` | `2ca359b67d` | Derived from the #95 file plus the TIM13, DMA1 stream 0/1 and USART3 handlers; the fw6 fault-handler removal is **not** carried |
| `STM32H723xG_flash.ld` | `b9dbedfa81` | Derived: D2 SRAM1/SRAM2 split and Ethernet descriptor asserts kept; `.sensor_dma` and `.fault_retained` (Backup SRAM) removed |
| `tools/ci/check_fdcan_config.py` and test | `8abc31bda1`, `d3f61c931f` | Copied |
| `tools/ci/check_stm32_memory.py` and test | `856e8b60e8`, `9d3cce63a0` | Copied; run with `--profile memory-init` |

Added from the STM32H7 HAL driver tag v1.11.6 (the tag whose blobs match the tree's HAL):
`stm32h7xx_hal_iwdg.h` `895c33b914`, `stm32h7xx_hal_iwdg.c` `23955db40f`.

Not carried (later phases): Option B (ZBLD, AS5040, native H723 drive), the ZLAC drive path
adapters, BMS and lift link, base status, micro-ROS glue, diagnostics UART, fault capture,
sensor DMA and MB7060 adapters, FDCAN adapter and its tests, the Renode rig, and
`oamr_board_smoke`.

## 6. What the owner has to regenerate or check in CubeMX

CubeMX was not run. The .ioc was edited as text and the generated code was kept consistent by
hand. Open the project in CubeMX 6.18.1 (FW_H7 V1.13.0) and:

1. **IWDG1** was added to the .ioc as text: `Mcu.IP21=IWDG1`, `Mcu.IPNb=23`,
   `IWDG1.IPParameters=Prescaler,Reload`, `IWDG1.Prescaler=IWDG_PRESCALER_32`,
   `IWDG1.Reload=499`, and `15-MX_IWDG1_Init-IWDG1-false-HAL-true` in
   `ProjectManager.functionlistsort`. Check that CubeMX reads these keys (key names and the
   window setting are the points to confirm), save, regenerate, and compare: the generated
   `MX_IWDG1_Init` must equal the hand-written one; `.mxproject` and
   `cmake/stm32cubemx/CMakeLists.txt` will be rewritten.
2. **DMA1, TIM13 and USART3** are generated in the carried fw6 style (`MX_DMA_Init`,
   `MX_TIM13_Init` with `HAL_TIM_OC_Init`, `MX_USART3_UART_Init`, TIM13 MSP and handlers).
   Regeneration may reorder them or move the TIM13 MSP into the generated block; keep the
   USER CODE sections (the board hooks in `main.c` are all inside them).
3. **SWO**: for an SWO console enable the trace pin (SYS "Trace Asynchronous SW") so PB3 is
   configured; not done here.
4. **TIM13 prescaler**: keep 47 (2 MHz) or change to 95 for 1 MHz. If it changes, update
   `OAMR_TIM13_PRESCALER`; `test_ioc_contract` fails until both agree.
5. **The interrupt for FDCAN3** is enabled in the .ioc (`FDCAN3_IT0_IRQn`); its handler is in
   `stm32h7xx_it.c`. Nothing starts the peripheral in this phase.
6. Option bytes: IWDG1 software mode (`IWDG1_HW` cleared).
7. Re-run: `python3 tools/ci/check_fdcan_config.py`, `python3 tools/ci/check_stm32_memory.py
   --profile memory-init ...` and the host tests; they read the .ioc and `main.c` as text.

## 7. Findings in the carried material

- **TIM13 rate.** `MX_TIM13_Init`, `mb7060_sensor_now_us()` and its test in fw6 treat TIM13 as
  1 MHz ("48 MHz / 48"). With APB1 at 48 MHz and the /2 APB prescaler the kernel clock is
  96 MHz, so the count is 2 MHz: sensor ages and timeouts built on it are half of real time,
  and the 16-bit counter wraps every 32.768 ms, not 65.5 ms, so a reader that must be called at
  least once per wrap needs to run twice as often. The comment in the carried `main.c` was
  corrected; the MB7060 adapter is Phase 2 and has to use `OAMR_TIM13_TICK_HZ` or the
  prescaler has to change.
- **Stale comments.** fw6 `main.c` says FDCAN1 and FDCAN3 have an "8-element TX FIFO"; the .ioc and
  code have 4. Corrected.
- **UART TX exceptions** (PA0, PC12, PF7, PE1) are unchanged from #95 and still sit in
  `USER CODE BEGIN 2`.
- **Pin-map correction**: PE2 is CN10 pin 25 (see the pin proposal, section 2).

## 8. Verification

Run from the repository root; the Python and CMake commands are the ones the workflows run.

```
for d in tests/host/*/; do cmake -S $d -B build/host/$(basename $d) -G Ninja && \
  cmake --build build/host/$(basename $d) && ctest --test-dir build/host/$(basename $d); done
python3 -m unittest discover -s tests
(cd tools/ci && python3 -m unittest discover -s . -p 'test_*.py')
cd boards/stm32/OpenAMRobot && cmake --preset Release && cmake --build --preset Release
python3 ../../../tools/ci/check_dma_placement.py build/Release/OpenAMRobot.elf
python3 ../../../tools/ci/check_stm32_memory.py --profile memory-init \
  --map build/Release/OpenAMRobot.map build/Release/OpenAMRobot.elf
python3 ../../../tools/ci/check_fdcan_config.py
```

Host tests are not hardware tests. Nothing here has been flashed. The static memory and
.ioc checks are source and map inspection. Reset-state behaviour of the pins, the ST-LINK MCO
accuracy, the FDCAN calibration-unit default, the IWDG timing and the watchdog freeze in the
debugger have not been measured on hardware.

# H723 base controller: Phase 1 baseline

Branch `feat/h723-base-port`, based on the draft PR #95 head `64b5848`. This phase gives the
NUCLEO-H723ZG a board port that starts safely, reports why it started, keeps a wrap-safe
64-bit clock, reads the stop and RESET inputs, samples the A and M voltages and supervises its
own main loop with a 100 ms watchdog. It does not start CAN, Ethernet, any UART or the drive,
and it implements neither micro-ROS nor USB. The approved pins are in
[phase1-pins](../hardware/stm32h723/phase1-pins.md).

## 1. Layers (I8 rule)

| Layer | Where | Rule |
|---|---|---|
| Core | `firmware/drive_core`, `firmware/common`, `firmware/drive` (the one core of PR #95) | **Not changed by this branch.** Portable C11, no HAL, no tick, no stack. |
| Portable base I/O modules | `firmware/timebase` (`tick_clock`), `firmware/safety_io` (`output_safe_state`, `reset_cause`, `debounce`, `dry_contact`, `loop_gate`), `firmware/battery_monitor` (`adc_divider`, `adc_average`) | New. They include only each other and `firmware/common/include/oamr/status.h`. The board hands them raw values or function pointers. |
| Board port | `boards/stm32/OpenAMRobot/App` (`board_boot`, `board_clock`, `board_io`, `board_sense`, `board_loop`, `board_watchdog`, `stm32h7_reset_flags`) and the generated `Core/` | Clocks, GPIO, ADC1, IWDG, TIM13. The only code that touches registers. |
| Board configuration | `boards/stm32/OpenAMRobot/Config/oamr_board_config.h`, `oamr_board_pins.h` | Pins, scaling, thresholds, timeouts, the transport selection. Plain C, no HAL include. |
| Tests | `tests/host/base_io` (ASan + UBSan), `tools/ci` | Host tests plus the .ioc contract test. |

Swap test: changing the board changes `boards/` and the config headers; changing a sensor
divider changes one constant in `oamr_board_config.h`; changing the micro-ROS transport changes
one value and one adapter. No file under `firmware/` names a board, pin, timer or peripheral.

## 2. What the image does

1. `main()` records the reset cause (RCC_RSR read once, then RMVF), then applies the output
   table, before `HAL_Init()`: every output gets its inactive level (CYCLE and MAKE first
   become inputs with the internal pull-down), then becomes a push-pull output.
2. The generated init runs: clock tree, GPIO (outputs, EXTI inputs), DMA1, TIM13 (started),
   FDCAN1/2/3 (configured, not started), SPI4, UARTs, USART3, Ethernet MAC (configured, not
   started), ADC1 (initialised and calibrated), then IWDG1 (the last call).
3. The main loop runs `board_loop_pass()`: clock, stop/RESET inputs (debounced), the A/M reading
   when due (every 20 ms), and then, as the last step, the watchdog refresh if every check of
   the pass passed. Nothing else runs.

Outputs at boot (all inactive): MB7060 triggers PE2, PE3, PG2, PG3 low; IMU chip select PE11
high; LD2 (PE1) low; CYCLE (PG0) and MAKE (PG1) low with the internal pull-down on. Each gets
its level in the data register first and becomes a push-pull output only afterwards. Until the
boot code runs the pins are not driven (analog reset state, RM0468 section 11.3.1), so an
external pull-down on CYCLE and MAKE (hardware, value TODO(Evans)) keeps those loads off then
and during every watchdog reset.

## 3. Board numbers and arithmetic

HSE is the 8 MHz MCO of the on-board ST-LINK in bypass mode (UM2407 section 7.5.1). PLL1:
8 MHz / 2 x 96 = 384 MHz VCO; P = /2 gives SYSCLK 192 MHz; HCLK = SYSCLK / 2 = 96 MHz; PCLK1 =
48 MHz; PLL1 Q = /8 = 48 MHz. **Bench item:** scope the 8 MHz on the robot's own power with the
ST-LINK USB unplugged (with a 3V3-only supply the ST-LINK is unpowered and there is no MCO,
UM2407 section 7.4). If it disappears, the board's own 8 MHz crystal is fitted instead, which
needs an .ioc change from HSE bypass to crystal (see section 7). The clock is not changed in
Phase 1.

**FDCAN** kernel clock is PLL1 Q, 48 MHz (`HAL_FDCAN_MspInit` selects `RCC_FDCANCLKSOURCE_PLL`;
`RCC.FDCANFreq_Value=48000000` in the .ioc). Bit rate = kernel / (prescaler x (1 + seg1 + seg2)):

| Bus | Prescaler | Time quantum | Seg1 / Seg2 | Bit | Rate | Device |
|---|---|---|---|---|---|---|
| FDCAN1 | 6 | 48 MHz / 6 = 8 MHz = 125 ns | 13 / 2 (16 tq) | 2 us | **500 kbit/s** | ZLAC8015D |
| FDCAN2 | 12 | 48 MHz / 12 = 4 MHz = 250 ns | 13 / 2 (16 tq) | 4 us | **250 kbit/s** | Daly BMS |
| FDCAN3 | 6 | 8 MHz = 125 ns | 13 / 2 (16 tq) | 2 us | **500 kbit/s** | lift node |

Sample point (1 + 13) / 16 = 87.5 % on all three. These values are compile-time asserted in
`oamr_board_config.h` and compared with the .ioc and `main.c` by `test_ioc_contract`. Two things
the arithmetic does not settle: the ST-LINK MCO accuracy is not given in UM2407 (measure it),
and the register FDCAN_CCU_CCFG has a printed reset value (0x00000004) that does not show the
"bypass calibration" bit its own description calls the default (RM0468 section 61.7.2): read it
back once on hardware.

**TIM13** (16 bit) sits on APB1. D2PPRE1 is /2 and TIMPRE is 0, so its kernel clock is
2 x PCLK1 = 96 MHz (RM0468 Rev 3 section 8.5.6, Table 53, page 332). **Prescaler 95** gives
96 MHz / 96 = **1 MHz**: one count is one microsecond and the counter wraps every
65.536 ms. This was 47 (2 MHz, 32.768 ms) in the carried .ioc; it was changed so that later
carry-overs from fw6 that assume a 1 MHz microsecond counter (the MB7060 sensor ages and
timeouts) are right without scaling. `.ioc`, `MX_TIM13_Init`, `OAMR_TIM13_PRESCALER` and the
tests were changed together.

**Clock.** `oamr_tick_clock` extends TIM13 to 64-bit microseconds with the 1 ms HAL tick as the
reference that counts wraps, so a stall of any length up to 2^31 ms is exact. A disagreement
larger than 2 ms, a reference that moves backwards, or a counter that resets is reported
(`RESYNCED` or `BACKWARDS`) and bumps an epoch; the returned time never decreases and is
never 0. Callers store the epoch with a timestamp and treat a different epoch as "reset"
(the loop resets the debouncers when it changes). The consumer-side check in `firmware/common`
is unchanged.

**IWDG1: 100 ms.** The counter runs from the LSI: 32 kHz typical, 29.4 to 33.6 kHz over
-40..125 C and 1.62..3.6 V (DS13313 Rev 5 Table 38, page 117; start-up 80 us typical, 130 us
maximum). Timeout = prescaler x (reload + 1) / f_LSI.

| | Prescaler | Reload | Count period | Timeout at 32 kHz | At 33.6 kHz (shortest) | At 29.4 kHz (longest) | Reload range |
|---|---|---|---|---|---|---|---|
| **chosen** | 8 | 399 | 250 us | **100.0 ms** | **95.2 ms** | 108.8 ms | up to 1.024 s |
| alternative | 4 | 799 | 125 us | 100.0 ms | 95.2 ms | 108.8 ms | up to 0.512 s |

Both give 100 ms; prescaler 8 is chosen because the 12-bit reload then reaches 4096 x 8 /
32 kHz = 1.024 s, so the timeout can be raised later without changing the prescaler, and 250 us
of resolution is far finer than needed. **Worst case: the loop must refresh within 95.2 ms**
(fastest LSI), so the main-loop stall budget is 45 ms (half of that, rounded down to 5 ms).
The timeout is the named parameter `OAMR_IWDG_TIMEOUT_MS` and the reload is derived from it.
**It is raised only if the bench shows that micro-ROS or the serial link legitimately blocks
the loop longer than the stall budget**; it is not raised to hide a stall. The counter is
frozen while a debugger halts the core (`DBGMCU_APB4FZ1.IWDG1`, bit 18, RM0468 page 3233, set
in `board_watchdog_freeze_in_debug` before the IWDG starts). The IWDG must be in software mode
(option byte IWDG1_HW = 0).

**Refresh placement.** The refresh is called from exactly one place, the last statement of
`board_loop_pass()` in `App/Src/board_loop.c`, thread mode only (an interrupt that calls
`board_watchdog_refresh` is counted and ignored). The pass first runs every check and reports
each to `oamr_loop_gate`: the clock produced a time, the inputs were read, the A/M reading is
younger than 60 ms. The gate allows the refresh only if every required check ran and passed
in that pass. A pass that fails a check, or a loop that is alive but no longer sampling,
therefore ends in an IWDG reset like a hung loop. `test_ioc_contract` checks that the refresh
appears once, in `board_loop.c`, after the gate, after every check and after the report of the
last one, and that nothing follows it.

**Reset cause.** RCC_RSR bits are cumulative and reset only by power-on reset, and several are
set together (an IWDG1 timeout also sets PINRSTF; a power-on reset also sets PINRSTF and
BORRSTF; RM0468 Table 52). The decoder picks the most specific: IWDG1, WWDG1, low-power
security, software, power-on, brown-out, pin. The portable interface is
`oamr_reset_record_capture`.

**Voltage sense.** See the pin assignments, section 3.4: one ADC1 regular sequence A then M,
16 samples averaged, 47 kohm / 3.9 kohm dividers (32 V is 2.452 V at the pin), parameters for
the 1 V all-open threshold and the undecided |A - M| difference.

## 4. Debug and transport

On the bench micro-ROS may run on USART3 through the ST-LINK VCP (PD8/PD9, 115200 baud in the
.ioc); this phase configures USART3 and sends nothing on it. On the robot micro-ROS is planned
over the H723's own USB OTG port (CDC); the ST-LINK USB is bench-only. Ethernet only once its
hard fault is fixed. `OAMR_MICROROS_TRANSPORT` is the one selection point; the transport sits
behind one adapter. PA9-PA12, PD10 and PG7 (USB OTG pins) are reserved and free. The debug
console belongs on SWO or RTT, not USART3. SWO is PB3 (SB32); the .ioc enables SWD only, so
the SWO trace pin is not configured yet. Ethernet stays in the .ioc; `HAL_ETH_Init` runs
(section 6) but nothing starts the MAC.

## 5. Files carried over from `fw6/integration-ab` (27ca0e6)

Source commit of the .ioc change: `fcdd88e`. "Copied" means byte-identical to the fw6 blob.

| File | fw6 blob | Action |
|---|---|---|
| `boards/stm32/OpenAMRobot/OpenAMRobot.ioc` | `a6e371eb9ac89f3d58d995b0f18b6fc66164bc50` | Copied; then IWDG1 and ADC1 added as text, TIM13 prescaler and the approved pins changed (section 7) |
| `Core/Inc/main.h` | `12c0eff4ff` | Copied; pin labels added |
| `Core/Inc/stm32h7xx_hal_conf.h` | `c9b4c89d57` | Copied; `HAL_IWDG_MODULE_ENABLED` and `HAL_ADC_MODULE_ENABLED` then enabled |
| `Core/Inc/stm32h7xx_it.h` | `5817bac5f5` | Copied; EXTI3 and EXTI15_10 handlers added |
| `Core/Src/stm32h7xx_hal_msp.c` | `da05aab653` | Copied; ADC1 MSP added |
| `Core/Src/main.c` | `ea346dffe3` | Derived: generated MX_* init kept, application calls and includes removed, comments corrected, board hooks added; ADC1 and the new pins added |
| `Core/Src/stm32h7xx_it.c` | `2ca359b67d` | Derived from the #95 file plus the TIM13, DMA1 stream 0/1 and USART3 handlers; the fw6 fault-handler removal is **not** carried; EXTI handlers added |
| `STM32H723xG_flash.ld` | `b9dbedfa81` | Derived: D2 SRAM1/SRAM2 split and Ethernet descriptor asserts kept; `.sensor_dma` and `.fault_retained` (Backup SRAM) removed |
| `tools/ci/check_fdcan_config.py` and test | `8abc31bda1`, `d3f61c931f` | Copied |
| `tools/ci/check_stm32_memory.py` and test | `856e8b60e8`, `9d3cce63a0` | Copied; run with `--profile memory-init` |

Added from the STM32H7 HAL driver tag v1.11.6 (the tag whose blobs match the tree's HAL):
`stm32h7xx_hal_iwdg.h` `895c33b914`, `stm32h7xx_hal_iwdg.c` `23955db40f`; `stm32h7xx_hal_adc.h`
`b7ac94d482`, `stm32h7xx_hal_adc_ex.h` `831891f002`, `stm32h7xx_ll_adc.h` `1703e9d95c`,
`stm32h7xx_hal_adc.c` `377449bcb8`, `stm32h7xx_hal_adc_ex.c` `425af8950a`.

Not carried (later phases): Option B (ZBLD, AS5040, native H723 drive), the ZLAC drive path
adapters, BMS and lift link, base status, micro-ROS glue, diagnostics UART, fault capture,
sensor DMA and MB7060 adapters, FDCAN adapter and its tests, the Renode rig, and
`oamr_board_smoke`.

## 6. Where the IWDG starts, and the blocking calls around it

The IWDG is started by `HAL_IWDG_Init` inside `MX_IWDG1_Init`, **the last generated init call**
(`main.c`: after `MX_UART5_Init` and `MX_ADC1_Init`, before `USER CODE BEGIN 2`). Everything
before it is **not** supervised, and it contains the calls below. After it only
`USER CODE BEGIN 2` runs: four `HAL_GPIO_DeInit`, one `HAL_GPIO_Init`, `board_clock_init` and
`board_loop_init`, which are register writes with no wait (tens of microseconds), then the
first loop pass (one A/M reading, 1.09 ms; at most about 12 ms if the ADC fails: one 2 ms
conversion timeout, then the 5 ms conversion-stop and 2 ms disable timeouts). The time from
the IWDG start to the first refresh is therefore about 1.2 ms, at most about 12 ms, against a
95.2 ms worst-case timeout: **no init step after the IWDG starts can trip it.**
`test_ioc_contract` checks that no `MX_` call follows `MX_IWDG1_Init`.

During `HAL_IWDG_Init` itself the counter already runs from its reset values (prescaler 4,
reload 4095: 4096 x 4 / 33.6 kHz = 488 ms at the shortest), and the HAL waits for the
register update with a 6145 ms bound (`HAL_IWDG_DEFAULT_TIMEOUT`, iwdg.c:130, from
6 x 256 x 1000 / (32000 / 128) + 1). If the update never completed, the IWDG would reset the
chip after at most about 0.5 s instead of letting the wait run out: fail-safe, not a hang.

Calls before the IWDG starts that can take 100 ms or more, or have no bound (all paths under
`Drivers/STM32H7xx_HAL_Driver/Src/` unless noted; the outputs are already in their safe state
when any of them runs, because `board_boot_safe_outputs` runs first):

| File:line | Call (where used) | Worst case |
|---|---|---|
| Core/Src/main.c:232 | `while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}` in `SystemClock_Config` | **unbounded** (no timeout) |
| stm32h7xx_hal_pwr_ex.c:353-355 (and 372-374) | `HAL_PWREx_ConfigSupply`, wait for the supply to settle; only when the supply has not been configured yet | 1000 ms (`PWR_FLAG_SETTING_DELAY`, line 188) |
| stm32h7xx_hal_rcc.c:1100-1104 | `HAL_RCC_ClockConfig`, wait for the SYSCLK source switch | 5000 ms (`CLOCKSWITCH_TIMEOUT_VALUE`, stm32h7xx_hal_rcc.h:8017) |
| stm32h7xx_hal_rcc.c:446-450 | `HAL_RCC_OscConfig`, wait for HSE ready (the ST-LINK MCO) | 100 ms (`HSE_STARTUP_TIMEOUT`, Core/Inc/stm32h7xx_hal_conf.h:113) |
| stm32h7xx_hal_rcc.c:782-786, 829-833, 846-850 | `HAL_RCC_OscConfig`, PLL off / on / ready | 2 ms each (`PLL_TIMEOUT_VALUE`) |
| stm32h7xx_hal_uart.c:3371 and 3389 (via 3430-3438) | `UART_CheckIdleState` in every `HAL_UART_Init`: TEACK and REACK wait. Seven calls: UART4, UART5, UART7, UART8, USART2, USART3, USART6 | **effectively unbounded**: `HAL_UART_TIMEOUT_VALUE` is 0x1FFFFFF ms = 9.3 h (stm32h7xx_hal_uart.h:718); completes at once when the kernel clock runs |
| stm32h7xx_hal_eth.c:367-372 | `HAL_ETH_Init` (from `MX_ETH_Init`): MAC software-reset wait; needs the 50 MHz RMII reference clock from the PHY | 500 ms (`ETH_SWRESET_TIMEOUT`, stm32h7xx_hal_eth.h:50); an error ends in `Error_Handler` (an endless loop with interrupts off) |
| stm32h7xx_hal_adc_ex.c:155-158 | `HAL_ADCEx_Calibration_Start` (in `MX_ADC1_Init`): the bound is a loop count, 633,600,000 iterations (adc_ex.c:67), not a time | at least 3.3 s at 192 MHz (1 cycle per iteration), several times that in practice; the calibration normally takes 16,510 ADC cycles = 0.7 ms |
| Core/Src/main.c:1123 | `Error_Handler`: `__disable_irq(); while (1)` | endless: before the IWDG starts the controller stays here with every output in its safe state; after it starts nothing calls it, and a reset follows within 95-109 ms |

Shorter waits on the same path, each below 100 ms: `HAL_FDCAN_Init` twice per instance,
three instances, 10 ms each (fdcan.c:415-420, 436-442, `FDCAN_TIMEOUT_VALUE` line 203): at most
60 ms in total; `HAL_DMA_Init` 5 ms (dma.c:262-268); `HAL_ADC_Init` / `ADC_Enable` /
`ADC_Disable` 2 ms each (adc.c:3711-3726, 3789-3791) and the 10 us regulator start-up;
`HAL_RCC_OscConfig` HSI 2 ms (rcc.c:497-501 and others). `HAL_Init` waits for nothing, and
`ExitRun0Mode` (system_stm32h7xx.c:474) is defined but not called from `SystemInit`.

**Main loop** (after the IWDG starts): `board_clock_now_us`, `board_io_poll` and the gate do
not wait. `board_sense_sample` waits at most 2 ms per conversion
(`OAMR_SENSE_CONVERSION_TIMEOUT_MS`) and gives up at the first failure, so a failing ADC costs
at most about 9 ms in a pass (2 ms conversion timeout, 5 ms `ADC_STOP_CONVERSION_TIMEOUT`
in `HAL_ADC_Stop`, adc.h:1254 and adc.c:3645, and 2 ms disable); a good reading takes
1.09 ms. Both are inside the 45 ms stall budget, and a reading that fails for 60 ms stops the
refresh. There is no `HAL_Delay` and no `HAL_MAX_DELAY` anywhere in the carried code.

Consequence and options for the owner: an unbounded or multi-second wait before the IWDG
starts is a hang, not a reset (outputs stay safe, nothing recovers). If that is not
acceptable, the IWDG can be started earlier (an option-byte hardware watchdog, or moving
`MX_IWDG1_Init` before the UART and ETH init with a longer first timeout); that changes the
generated order and is not done here. TODO(Evans): decide, and whether `MX_ETH_Init` should
stay in the init sequence while Ethernet has a known hard fault.

## 7. What the owner has to regenerate or check in CubeMX

CubeMX was not run. The .ioc was edited as text and the generated code was kept consistent by
hand. Open the project in CubeMX 6.18.1 (FW_H7 V1.13.0) and:

1. **IWDG1**: `IWDG1.Prescaler=IWDG_PRESCALER_8`, `IWDG1.Reload=399` (100 ms). Check that CubeMX
   reads these keys, regenerate, and compare: `MX_IWDG1_Init` must equal the hand-written
   one. `Mcu.IP21`, `Mcu.IPNb` and the function order (`16-MX_IWDG1_Init` last) were also
   added by hand.
2. **ADC1** was added as text: `Mcu.IP22=ADC1`, the `ADC1.*` keys (16 bit, scan, 2 regular
   ranks: INP15 then INP10, 810.5 cycles, software start, `ADC_CLOCK_SYNC_PCLK_DIV4`),
   `PA3.Signal=ADC1_INP15` and `PC0.Signal=ADC1_INP10`, and `15-MX_ADC1_Init-ADC1` in the function
   list. Check the key names and the pin signal names (CubeMX may offer the ADC123 name for
   PC0), the ADC clock choice (the HAL derives BOOST from it) and that the generated
   `HAL_ADC_MspInit` matches the hand-written one in `stm32h7xx_hal_msp.c`. The calibration
   call is in `USER CODE BEGIN ADC1_Init 2`.
3. **GPIO and EXTI**: `PG0`/`PG1` (labels `CYCLE_OUT`/`MAKE_OUT`, pull-down), `PD14`/`PD15`/`PF3`/
   `PG12` (labels `STOP_CH1_IN`, `STOP_CH2_IN`, `RESET_DIAG_IN`, `IMU_INT1_IN`, `GPXTIn`, pull-up, both
   edges), `NVIC.EXTI3_IRQn` and `NVIC.EXTI15_10_IRQn` (priority 5). Compare the generated
   `MX_GPIO_Init` and the EXTI handlers in `stm32h7xx_it.c` (the hand-written
   `EXTI15_10_IRQHandler` calls `HAL_GPIO_EXTI_IRQHandler` once per pin; CubeMX may generate it
   differently, in which case keep a call for each of the three pins).
4. **TIM13 prescaler** is 95 (1 MHz). The tests fail until `.ioc`, `main.c` and `OAMR_TIM13_PRESCALER`
   agree.
5. **DMA1, TIM13 and USART3** are generated in the carried fw6 style. Regeneration may reorder
   them or move the TIM13 MSP into the generated block; keep the USER CODE sections.
6. **SWO**: for an SWO console enable the trace pin (SYS "Trace Asynchronous SW") so PB3 is
   configured; not done here.
7. **HSE crystal, only if the bench item fails** (section 3): change RCC from "BYPASS Clock
   Source" to "Crystal/Ceramic Resonator" for HSE (`PH0-OSC_IN` mode, add PH1), `RCC_HSE_BYPASS` to
   `RCC_HSE_ON` in `SystemClock_Config`, and set the solder bridges for the on-board crystal per
   UM2407 section 7.5.1 (the MCO setting is SB45 on, SB44/SB46/SB3/SB4 off). TODO(Evans), hardware.
8. **USB OTG (later phase)**: not in the .ioc. When added, PA11/PA12 and the other USB pins are
   free; the transport adapter changes, not the core.
9. Option bytes: IWDG1 software mode (`IWDG1_HW` cleared).
10. Re-run: `python3 tools/ci/check_fdcan_config.py`, `python3 tools/ci/check_stm32_memory.py
    --profile memory-init ...` and the host tests; they read the .ioc and `main.c` as text.

## 8. Findings in the carried material

- **TIM13 rate (fixed here).** `MX_TIM13_Init`, `mb7060_sensor_now_us()` and its test in fw6 treat
  TIM13 as 1 MHz ("48 MHz / 48"). With APB1 at 48 MHz and the /2 APB prescaler the kernel
  clock is 96 MHz, so prescaler 47 counted at 2 MHz. Prescaler 95 now makes it 1 MHz; the
  carried comment was corrected.
- **Stale comments.** fw6 `main.c` says FDCAN1 and FDCAN3 have an "8-element TX FIFO"; the .ioc
  and code have 4. Corrected.
- **UART TX exceptions** (PA0, PC12, PF7, PE1) are unchanged from #95 and still sit in
  `USER CODE BEGIN 2`.
- **Pin-map correction**: PE2 is CN10 pin 25 (D31) (pin assignments, section 2).
- **A/M source impedance**: the 3.6 kohm divider is far above the 170 ohm of DS13313 Table 80;
  the filter capacitor on the board decides the accuracy (hardware TODO(Evans)).

## 9. Verification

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
accuracy, the FDCAN calibration-unit default, the IWDG timing, the watchdog freeze in the
debugger, the ADC readings with the real filter and the contact-block bounce have not been
measured on hardware.

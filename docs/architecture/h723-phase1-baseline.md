# H723 base controller: Phase 1 baseline

Branch `feat/h723-base-port`, based on the draft PR #95 head `64b5848`. This phase gives the
NUCLEO-H723ZG a board port that starts safely, reports why it started, keeps a wrap-safe
64-bit clock, samples the A battery voltage and supervises its
own boot and main loop with a watchdog (500 ms boot period, 100 ms run period). It does not start CAN, any UART or the drive and does not initialise Ethernet,
and it implements neither micro-ROS nor USB. The approved pins are in
[phase2-pins](../hardware/stm32h723/phase2-pins.md).

## 1. Layers (I8 rule)

| Layer | Where | Rule |
|---|---|---|
| Core | `firmware/drive_core`, `firmware/common`, `firmware/drive` (the one core of PR #95) | **Not changed by this branch.** Portable C11, no HAL, no tick, no stack. |
| Portable base I/O modules | `firmware/timebase` (`tick_clock`), `firmware/safety_io` (`output_safe_state`, `reset_cause`, `debounce`, `loop_gate`, `iwdg_timing`), `firmware/battery_monitor` (`adc_divider`, `adc_average`) | New. They include only each other and `firmware/common/include/oamr/status.h`. The board hands them raw values or function pointers. |
| Board port | `boards/stm32/OpenAMRobot/App` (`board_boot`, `board_clock`, `board_io`, `board_sense`, `board_loop`, `board_watchdog`, `board_debug`, `stm32h7_reset_flags`) and the generated `Core/` | Clocks, GPIO, ADC1, IWDG, TIM13. The only code that touches registers. |
| Board configuration | `boards/stm32/OpenAMRobot/Config/oamr_board_config.h`, `oamr_board_pins.h` | Pins, scaling, thresholds, timeouts, the transport selection. Plain C, no HAL include. |
| Tests | `tests/host/base_io` (ASan + UBSan), `tools/ci` | Host tests plus the .ioc contract test. |

Swap test: changing the board changes `boards/` and the config headers; changing a sensor
divider changes one constant in `oamr_board_config.h`; changing the micro-ROS transport changes
one value and one adapter. No file under `firmware/` names a board, pin, timer or peripheral.

## 2. What the image does

1. `main()` records the reset cause (RCC_RSR read once, then RMVF; logged in `board_reset_log`), then
   applies the output table, before `HAL_Init()`: every output gets its inactive level (the reserved
   outputs PG0 and PG1 first become inputs with the internal pull-down), then becomes a push-pull output.
2. `HAL_Init()`, then **the watchdog starts** with the 500 ms boot period, before the clock tree,
   PWR, UART, ADC and FDCAN init. Nothing refreshes it during init.
3. The generated init runs: clock tree, GPIO (outputs, EXTI inputs), TIM13 (started),
   FDCAN1/2/3 (configured, not started), SPI4, UARTs, USART3, Ethernet (kept in the .ioc, **not
   initialised**: `OAMR_ETH_ENABLE` is 0), ADC1 (initialised and calibrated). The generated
   `MX_IWDG1_Init` is a no-op, the watchdog is already running.
4. Just before the main loop the watchdog **switches to the 100 ms run period** and is refreshed once.
5. The main loop runs `board_loop_pass()`: clock, the A reading
   when due (every 20 ms), and then, as the last step, the watchdog refresh if every check of
   the pass passed. Nothing else runs.

Outputs at boot (all inactive): MB7060 triggers PE2, PE3, PG2, PG3 low; IMU chip select PE11
high; LD2 (PE1) low; the reserved outputs PG0 and PG1 low with the internal pull-down on. Each gets
its level in the data register first and becomes a push-pull output only afterwards. Until the
boot code runs, and again during every watchdog reset, the pins are not driven (analog reset state,
RM0468 section 11.3.1), so an external pull-down on PG0 and PG1 (hardware, value TODO(Evans))
keeps those loads off then. A hang anywhere in init now ends in a watchdog reset with the outputs
low through it.

The reset cause of the previous boot is in `board_reset_log` (magic, cause, raw RCC_RSR flags, name,
unplanned), a variable a debugger reads. There is no console yet; a later SWO/ITM or RTT console
prints it at boot. SWO (PB3) is not configured yet.

## 3. Board numbers and arithmetic

HSE is the 8 MHz MCO of the on-board ST-LINK in bypass mode (UM2407 section 7.5.1). PLL1:
8 MHz / 2 x 96 = 384 MHz VCO; P = /2 gives SYSCLK 192 MHz; HCLK = SYSCLK / 2 = 96 MHz; PCLK1 =
48 MHz; PLL1 Q = /8 = 48 MHz. The numbers are in `Config/oamr_clock_config.h`, which also holds the
alternative source, the 25 MHz crystal X3 (build option `OAMR_HSE_SOURCE`, same SYSCLK, FDCAN and
peripheral clocks; `docs/hardware/stm32h723/clock-source-x3.md`). **First power-up item:** scope the
8 MHz on the robot's own power with the ST-LINK USB unplugged (with a 3V3-only supply the ST-LINK is
unpowered and there is no MCO, UM2407 section 7.4). If it disappears, there is no other HSE source on
the board as delivered (X3 is not provided, UM2407 section 7.5.1) and the 25 MHz option is the route; the
.ioc then changes from HSE bypass to crystal (see section 7). The default clock is not changed.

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

**Clock health (independent firmware audit, 18 Dec, finding H1; 19 Dec spot-check).** The per-step
comparison alone does not detect a stopped TIM13: with the HAL tick advancing 1 ms per call, every step has 0 fine
ticks against 1000 expected, inside the 2 ms tolerance. `oamr_tick_clock` therefore keeps **time** and **proof**
apart.

*Time* is reconstructed from the HAL tick: a step in which the 16-bit counter wrapped whole times is still added
(the tick says how many wraps), and its status is OK. That is exactly why it proves nothing: a counter that is stopped,
or that is sampled every 65 ms (one whole wrap, 65.5 ms at 1 MHz), reads the same value twice and the reconstruction
fills in the wrap. The first fix counted such inferred wraps as measured progress, and a constant count sampled every
65 ms passed 10,000 of 10,000 updates.

*Proof* is gathered only from steps in which the raw modular delta is itself within the tolerance of the elapsed
reference time, with no whole wrap inferred. A running counter does that for any gap up to the range less the
tolerance (63 ms); a stopped one does it only for a gap within the tolerance, where its missing progress shows at once.
Those steps feed a window; the running difference (fine ticks minus reference time times 1000) is checked at every
step and must stay within one tolerance (the errors of single steps cancel, so the tolerance does not grow with the
window). A stopped counter leaves it within 3 reference ms **whatever the phase of the window** (the first version
compared the totals only when a 20 ms window was complete and could take 21 ms: the freeze fell in the middle of a window
and the shortfall equalled the tolerance); the test starts the freeze at every phase from 0 to 44 ms with three step
patterns. A step that inferred a wrap, or that reported RESYNCED or BACKWARDS, breaks continuity and starts the window
again. A window of 20 ms of proven time refreshes the proof. The proof is **fresh** while the last refresh is at most
80 ms old (4 windows, below the 95 ms shortest run period, asserted in `oamr_board_config.h`).

The loop acts on time only when the status is OK **and** the proof is fresh (`board_clock_usable`, the one test; the
loop gate takes it as the clock check). A counter sampled so slowly that nothing is proven (a stopped counter at any
gap above 2 ms, a loop slower than 63 ms) stops the refresh within 80 ms; a healthy counter at any gap up to 63 ms
keeps it, with a refresh of the proof every window; a healthy stall of 45 ms (the service budget) keeps it, and a longer
healthy stall withholds the refresh until one window of ordinary passes has completed (20 ms later).

*Start and service (independent firmware audit, 19 Dec round-4 spot-check).* The clock starts **unproven**. Before, the first sample
credited the proof (`proof_ref_ms` was set to the reference time of the start), so STARTED and every pass until the proof
aged counted as usable: an unchanged first pass refreshed the watchdog, and a TIM13 frozen from the start was still usable
65 ms after the first sample (invalid only at 130 ms). The proof is now earned by a completed window of 20 ms of proven time, and nothing else (`proof_valid`);
every break in continuity (RESYNCED, BACKWARDS, a latched failure) clears it. Age is measured in reference time, so a
reference that does not advance would have kept any proof fresh for ever, and both inputs frozen after 40 healthy ms fed the
watchdog on 10,000 of 10,000 passes. Two rules end that: (1) more than 8 consecutive updates in which neither TIM13 nor the HAL
tick moved make the proof void (`unchanged_passes`; a pass takes at least some hundred cycles, so 8 passes do not fit in one
1 us tick of TIM13 on any board estimate, but that is an estimate: bench item 22 measures the shortest pass, and a loop faster
than that loses validity for a few passes at a time, the safe side); (2) the watchdog is refreshed only on **new, checked
progress** (`board_clock_take_progress`, true once per checked advance of the HAL tick and only while proven), as an extra
condition after the loop gate. A loop faster than 1 ms therefore refreshes once per HAL tick, not once per pass. The consumers
that accept equal time, the debounce of the inputs and the age of the A/M reading, are called only from the `clock_ok` branch of
`board_loop_pass()`; the class "every path that reports time valid or serves the watchdog goes through the proof" is held by
`test_every_path_that_reports_time_valid_goes_through_the_proof` (no `oamr_tick_status_ok` in board code, one judge, one refresh
behind gate and progress). The switch from the boot period to the run period (`board_watchdog_switch_to_run`) is a separate,
intentional reload and is not a refresh by the loop. After the start the first 19 passes of 1 ms are invalid by design (the inputs
are dropped, nothing is refreshed) and the first refresh is one window plus one pass later, well inside the 95 ms run period
(`_Static_assert` in `oamr_board_config.h`); the time from the start to the first refresh on the board is a bench item (22).

*Jumps.* Service mode (`oamr_tick_clock_init_service`, used by `board_clock_init`) latches the first unexpected
jump: a step in which the counter and the HAL tick disagree by more than the tolerance (RESYNCED; a counter that jumps, a
tick that is held off for 3 ms) or a reference that goes backwards. There is no deliberate re-baseline in service, so
nothing is lost by latching, and the reset that follows is the safe answer to a clock that cannot be trusted. This does
**not** promise to detect every re-initialisation of TIM13: one that lands on a value consistent with the elapsed time
(a phase-matched reset) cannot be told from a running counter, and a unit test says so. A latched failure keeps
every status FAILED until reset, the epoch changes once, the time follows the HAL tick alone, `board_loop_pass()` drops the debounced inputs
and the A/M reading and does not refresh the watchdog.

*Other pollers.* `board_loop_time_valid()` returns the clock check of the latest pass. A poller that is not inside the
`if (clock_ok)` block of `board_loop_pass()` must be guarded with it. In particular the micro-ROS poll of a later phase
(`board_uros_poll()` exists only on the branch that adds it; there it is called from `board_loop_pass()` on a failed
clock, although drive, BMS, base and lift polling and the refresh stop): after merging, move that call inside the
`if (clock_ok)` block, or wrap it in `if (board_loop_time_valid())`, and do the same for any status or permit retry
that must stop when the clock does. `test_the_time_guard_for_other_pollers` shows the pattern.

Covered by `test_tick_clock` (the unit, 28 tests) and `test_board_loop_clock`, which compiles the real
`board_loop.c` against host stand-ins. Not covered by any host test, and listed in the bench checklist: that TIM13 really stops,
and the reset follows, on the board.

**IWDG1: boot period and run period.** The counter runs from the LSI: 32 kHz typical, 29.4 to
33.6 kHz over -40..125 C (DS13313 Rev 5 Table 38, page 117; start-up 80 us typical, 130 us maximum).
Timeout = prescaler x (reload + 1) / f_LSI. One prescaler, /8 (PR code 1, one count 250 us), for both
periods; only the reload changes. /8 is the smallest prescaler whose 4096 counts reach 1 s, so either
timeout can be lengthened without a prescaler change.

| Period | Reload | Nominal | At 33.6 kHz (shortest) | At 29.4 kHz (longest) | When |
|---|---|---|---|---|---|
| **boot** (`OAMR_IWDG_BOOT_TIMEOUT_MS`) | 1999 | 500 ms | 476.2 ms | 544.2 ms | from right after `HAL_Init` to the switch, no refresh |
| **run** (`OAMR_IWDG_RUN_TIMEOUT_MS`) | 399 | 100 ms | **95.2 ms** | 108.8 ms | from the switch on, refreshed by the main loop |

The run worst case: the loop must refresh within 95.2 ms (fastest LSI), so the main-loop stall
budget is 45 ms. It is raised only if the bench shows that micro-ROS or the serial link legitimately
blocks the loop longer than that. The counter is frozen while a debugger halts the core **in a Debug
build only** (`DBGMCU_APB4FZ1.IWDG1`, bit 18, RM0468 page 3233, set before the start). A Release build
clears the bit explicitly (`__HAL_DBGMCU_UnFreeze_IWDG1`; the register survives a system reset), so a halted
core is reset like a hung one (independent firmware audit, 19 Dec spot-check, option B;
`board_watchdog_configure_debug_halt()`; checked in the image by `tools/ci/check_iwdg_freeze.py`). The option bytes stay in
software mode (`IWDG1_HW` = 0, the factory default): a bench item checks it.

**The switch (RM0468 Rev 3 section 50.3.3 and IWDG_SR, section 50.4.4).** Start: write 0xCCCC (the
counter starts from its reset reload, /4 and 0xFFF, 487.6 ms at the fastest LSI), then 0x5555, PR,
RLR, wait for PVU, RVU and WVU to clear, 0xAAAA (this is the start, not a refresh during init).
Switch: 0x5555, PR, RLR, the same wait, 0xAAAA, once. The flags clear in up to five RC cycles
(0.17 ms at 29.4 kHz); the wait is bounded at 2 ms of HAL ticks (`OAMR_IWDG_UPDATE_WAIT_MAX_MS`), at most
a tenth of the shortest boot period (476 ms), and static asserts and a host test check that. If the
wait expires nothing is refreshed and the board resets at the end of the boot period, so the wait can
never keep a hung board alive. `oamr_iwdg_timing` is the portable arithmetic (prescaler divider,
reload, timeout at a given LSI), host-tested against these numbers.

**Boot period choice and estimate.** The owner's rule is 2 to 3 times the measured init time; init is
not measured yet. Estimate from the code, main contributors: HSE in bypass up to 1 ms (the HAL allows
100 ms); PLL1 lock 15 / 50 / 150 us (DS13313 Table 39); PWR and voltage scaling tens of us; seven
UART inits under 1 ms in total; three FDCAN inits about 0.1 ms each; ADC1 init and calibration about
1 ms (16,510 cycles at 24 MHz = 0.69 ms, Table 80); DMA, TIM13, SPI4, GPIO tens of us; Ethernet
skipped (it would add up to 500 ms). **About 5 ms, between 3 and 10 ms**, so 10 to 30 ms by the rule.
500 ms is kept until the bench measures the init time (`board_debug_init_time_ms` in the Debug build)
and sets `OAMR_IWDG_BOOT_TIMEOUT_MS` to 2 to 3 times it.

**What the .ioc holds.** The .ioc can hold one IWDG setting. It holds the **run values** (prescaler
8, reload 399), which is what the generated `MX_IWDG1_Init` would write. That function returns at once
because the board code has already started the watchdog (USER CODE IWDG1_Init 0). The boot values
live only in `oamr_board_config.h`. This is a hand edit to compare after a CubeMX regeneration.

**Refresh placement.** The refresh is called from exactly one place, the last statement of
`board_loop_pass()` in `App/Src/board_loop.c`, thread mode, run period only (`board_watchdog_refresh`
refuses, and counts a violation, in the boot period and from an interrupt). The pass first runs every
check and reports each to `oamr_loop_gate`: the clock produced a time, the A
reading is younger than 60 ms. The gate allows the refresh only if every required check ran and
passed. A stalled or failing pass therefore ends in a reset like a hung loop. `test_ioc_contract`
checks the order in the source. In the Debug build only, `board_debug_stall_request` (set from a
debugger) makes the next pass spin before any check, to test exactly this.

**stdio (independent firmware audit, 18 Dec, finding H7).** The CubeMX `Core/Src/syscalls.c` defines `_read` and `_write`
as weak functions that call `__io_getchar` and `__io_putchar`, which are weak too and which nothing here defines
(the BSP versions are compiled only with `USE_COM_LOG`, which is 0). If any library routine (`printf`, `puts`,
`fgetc`, an assertion or error message of a linked library) pulled them in, the call of the missing hook would be
resolved to a no-op: `_write` would report the whole buffer written and `_read` the whole request read, filling the
caller's buffer with whatever was left in a register, and nothing would say so. `App/Src/board_stdio.c` now defines `_read` and `_write` as strong
functions that fail with -1 and `errno = ENOSYS` and never call a hook; the weak ones are not linked. The shipped
Release and Debug images of this branch link no stdio at all (`nm` shows no `_write`, `_read`, `printf` or `__io_*` symbol
and the map has no reference to them), so the policy matters for images that add a library that uses stdio (the
micro-ROS client of the later phases): there it is what a stray call hits. A console, if one is wanted, is a separate
bounded sink and must not share a transport with an agent link. Checked on the target C library in Renode
(`tests/renode/stdio_smoke`: `write`, `read`, `printf`, `fputs` and `fgetc` all fail with ENOSYS, and the same image without
the file shows the silent success) and by `test_board_stdio` and `test_stdio_has_no_absent_hook_path` on the host.

**Reset cause.** RCC_RSR bits are cumulative and reset only by power-on reset, and several are
set together (an IWDG1 timeout also sets PINRSTF; a power-on reset also sets PINRSTF and
BORRSTF; RM0468 Table 52). The decoder picks the most specific: IWDG1, WWDG1, low-power
security, software, power-on, brown-out, pin. The portable interface is
`oamr_reset_record_capture`.

**Voltage sense.** See the pin assignments, section 6: one software-started, polled ADC1 conversion of A (the
battery voltage) at 12 bits, 16 conversions averaged in firmware (code 4095 full scale), 47 kohm / 3.9 kohm divider
(32 V is 2.452 V at the pin), 100 nF at the ADC pin. Architecture E (7.17-K) removed the M input, the contact inputs
and the contactor outputs of the earlier design.

## 4. Debug and transport

micro-ROS talks to the host over a UART, on the bench and on the robot (no USB, no Ethernet). On the bench it is
USART3 through the ST-LINK VCP (PD8/PD9, 115200 baud in the .ioc); on the robot it is UART9 (PD14 RX, PD15 TX, AF11,
115200 baud) wired to the UART header J8 of the reComputer Robotics J4011 (decision record: docs/hardware/stm32h723/y32-and-robot-uart-proposal.md).
`OAMR_MICROROS_UART` in `oamr_board_config.h` is the one selection point; the byte path sits behind one adapter
(`oamr_byte_transport_t`, `App/Src/board_transport.c`). Receive is the RXNE interrupt into a 1024-byte ring buffer
(`firmware/transport`, tested on the host and in Renode); transmit is polled and bounded; there is no DMA and no IDLE
flag. The sensor UARTs are initialised and have no receive path. Nothing reads the ring until micro-ROS exists
(step 2.4). The debug
console belongs on SWO or RTT, not USART3. SWO is PB3 (SB32); the .ioc enables SWD only, so
the SWO trace pin is not configured yet. Ethernet stays in the .ioc and in the generated
`MX_ETH_Init`, which returns at once while `OAMR_ETH_ENABLE` is 0 (the default); nothing starts the MAC.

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
| `Core/Src/stm32h7xx_it.c` | `2ca359b67d` | Derived from the #95 file plus the TIM13 and USART3 handlers (the DMA1 stream 0/1 handlers were removed in step 2.1); the fw6 fault-handler removal is **not** carried; EXTI handlers added |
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

The IWDG starts right after `HAL_Init()` (after the reset-cause capture and the boot safe output
states, which are register writes with no waits), **before** `SystemClock_Config` and every
peripheral init. So the boot period (476 to 544 ms) covers every call in init, and a call that does
not return, or one that returns an error into `Error_Handler` (which spins with interrupts off), ends
in a reset. The outputs stay low through it. A board that cannot finish init resets about every
half second.

Not covered, because it runs before the watchdog starts: the reset-cause capture, the safe output
states, `MPU_Config`, `HAL_Init` itself and, before all of them, what `Reset_Handler` does before `main`.
The first four are register writes with no waits (SysTick and flash setup). **The last one does wait**
(independent firmware audit, 18 Dec, finding H4; an earlier version of this section wrongly said the
function was not called): `Reset_Handler` calls `ExitRun0Mode` (system_stm32h7xx.c) first, before `.data`
and `.bss` are initialised, which enables the LDO and waits for `PWR_CSR1.ACTVOSRDY`. The vendor loop had no
limit, so a regulator that never reported ready hung the core before every safeguard in this document.

*What is allowed there.* RM0468 (Rev 3) section 6.4.1 allows no RAM write in Run* mode until ACTVOSRDY is
set. The first version of the bounded wait was C and was register-only in the Release image, but in the
Debug image (-O0) the function called a helper that pushed LR, and the helper stored locals before its
first read (independent firmware audit, 19 Dec spot-check). `ExitRun0Mode` is therefore now **naked
assembly**: no prologue, no stack frame, only flash literals and the three registers PWR_CR3, PWR_CSR1 and
SCB_AIRCR, in every build. `tools/ci/check_early_boot.py` disassembles every linked image (Debug and Release,
in the STM32 workflow) and fails on a push or pop, a call, or a store that is not to PWR_CR3 or SCB_AIRCR
through a flash-literal base, and checks that `Reset_Handler` stores nothing before it calls `ExitRun0Mode`
and that the read-count literal is the one in `oamr_early_boot.h`; its unit tests include the Debug shape of the
rejected version. The Renode check (`tests/renode/early_boot`, workflow `firmware-renode.yml`, Debug and Release,
with a negative control that must fail on the image of the commit before this fix) leaves all RAM regions (ITCM,
DTCM, AXI SRAM, SRAM1, SRAM2, SRAM4) unmapped until the regulator is ready, so that any RAM write before then
fails the check. Setting SP and reading flash literals are fine and are all the path does.

*What the bound is.* `OAMR_EARLY_PWR_READY_MAX_READS` = 643,000 reads of PWR_CSR1, and then a reset. It is a
**count bound**, not a deadline. At the fastest HSI of the band quoted in DS13313 Table 36 (63.7 to 64.3 MHz;
TODO(Evans) confirm and add the drift over temperature and supply) and at an impossible one cycle per
iteration it is 10 ms, so the wait is **at least** 10 ms for any clock in the band; the real loop is five
instructions with a read over the bus bridges and takes several cycles per iteration, so the real wait is
several times longer, with no upper bound that anything depends on (no watchdog runs yet). 10 ms is a design
limit, not a datasheet value, and DS13313 gives no maximum for the wait after the PWR_CR3 write (the 550 us of
its Table 16 is the BOR0-release delay). The bench measures the time from the PWR_CR3 write to ACTVOSRDY and
the cycles per iteration (bench checklist 18) and the limit is set from them with margin.

*What a timeout does: 3 attempts, then a park (owner decision, independent firmware audit, 19 Dec round-4 spot-check, answer 13).*
A wait that times out counts one failed attempt in `RTC_BKP0R` (a backup register: RAM cannot be written yet, and a system reset does not
change it, RM0468 section 51.7.20), and the core writes SCB_AIRCR (SYSRESETREQ); it never goes on to `SystemInit`, the data
initialisation or any clock setting. SYSRESETREQ is **not a power-on reset** (RM0468 section 6.8.4): it cannot repair an invalid supply
selection or wiring, so a permanent supply fault must not loop for ever. After 3 failed waits the next entry **parks** before it
touches PWR_CR3: it clears the reset flags (`RCC_RSR.RMVF`) and sleeps in a WFI loop, with no clock advanced, no pin touched and the IWDG
not started. A parked board does not recover by itself: it needs an **external supervised reset (NRST) or a power cycle**, after which
a new sequence of 3 attempts starts. Recovery on the 2nd or 3rd wait clears the count as soon as the supply is ready. The count is trusted
only if `RCC_RSR.SFTRSTF` is set (the last reset was the software reset this code requested) and the register holds the marker
`0x4F41` in its upper half and a number from 0 to 3 in the lower half; otherwise it is 0, so a pin reset, a power-on reset or garbage
starts a fresh sequence even if the register survived (VBAT held). The write needs `PWR_CR1.DBP` (followed by a dummy read, RM0468 6.8.1);
the APB clock gate of the RTC (`RCC_APB4ENR.RTCAPBEN`) is set at reset (RM0468 8.7.47). If the register does not read back what was written,
the count cannot bound the loop and the first failed wait parks. Covered in Renode (ten scenarios, Debug and Release, `tests/renode/early_boot`):
never-ready gives exactly 3 resets and a park with no `main`, no RAM write and no access to any peripheral but PWR, RCC_RSR and RTC_BKP0R;
recovery on the 2nd and 3rd wait reaches `main` with the count cleared; a count of 3 after a software reset parks at the first entry without
touching PWR_CR3; the same count after a pin reset starts a new sequence; garbage and an unwritable register are handled as stated; two
negative controls (the image before the RAM fix, and the endless-reset-loop image) must fail. **Not verified on the board** (bench items 23
to 25): that the backup register can be written before ACTVOSRDY, the reset flags after a power-on reset with VBAT held, recovery by NRST
and by a power cycle, and the pin bias during the reset sequence and in the park (a hardware item, as for item 19).

The second wait for the same flag, in `SystemClock_Config` (the `VOSRDY` loop in the table below, and the
wait inside `HAL_PWREx_ConfigSupply`), is a different case: it runs after `HAL_Init` and after the
watchdog has started, so it is covered by the boot period (it is the first row of the table, and
`test_early_power_wait_is_bounded` checks that the watchdog starts before `SystemClock_Config`).

Blocking calls in init, with the HAL bound, and what the boot period does with them (all paths
under `Drivers/STM32H7xx_HAL_Driver/Src/` unless noted):

| File:line | Call (where used) | Bound | Against the boot period (476 ms) |
|---|---|---|---|
| Core/Src/main.c (the VOSRDY loop in `SystemClock_Config`) | `while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}` | none | cut by the watchdog |
| stm32h7xx_hal_pwr_ex.c:353-355 | `HAL_PWREx_ConfigSupply`, wait for the supply to settle; only when not yet configured | 1000 ms | cut by the watchdog if it ever took more than 0.5 s |
| stm32h7xx_hal_rcc.c:1100-1104 | `HAL_RCC_ClockConfig`, SYSCLK source switch | 5000 ms | cut by the watchdog |
| stm32h7xx_hal_rcc.c:446-450 | `HAL_RCC_OscConfig`, HSE ready (the ST-LINK MCO) | 100 ms | fits; on a timeout, `Error_Handler` then reset |
| stm32h7xx_hal_rcc.c:782-786, 829-833, 846-850 | `HAL_RCC_OscConfig`, PLL off / on / ready | 2 ms each | fits |
| stm32h7xx_hal_uart.c:3371, 3389 | `UART_CheckIdleState` in every `HAL_UART_Init` (7 calls) | about 9.3 h (0x1FFFFFF ms) | cut by the watchdog |
| stm32h7xx_hal_adc_ex.c:155-158 | `HAL_ADCEx_Calibration_Start`: a loop count of 633,600,000 iterations, not a time | at least 3.3 s at 192 MHz | cut by the watchdog; normally 0.7 ms |
| stm32h7xx_hal_fdcan.c:415-420, 436-442 | `HAL_FDCAN_Init`, twice per instance, 3 instances | 10 ms each, 60 ms in all | fits |
| stm32h7xx_hal_dma.c:262-268 | `HAL_DMA_Init` | 5 ms | fits |
| stm32h7xx_hal_adc.c:3711-3726, 3789-3791 | `ADC_Enable`, `ADC_Disable` | 2 ms each | fits |
| stm32h7xx_hal_eth.c:367-372 | `HAL_ETH_Init` MAC reset, needs the PHY clock | 500 ms | **skipped**: `OAMR_ETH_ENABLE` = 0 |
| Core/Src/main.c, `Error_Handler` | `__disable_irq(); while (1)` | none | the watchdog resets it |

The only legitimate wait that is long is the HSE start (100 ms bound, about 1 ms in practice), well
inside the period. If a bench measurement shows a legitimate step above a few tens of milliseconds,
the boot period is raised, not the checks removed.

**Time from start to switch.** Estimated 5 ms (above), measured on the bench. The switch happens before
the first loop pass, so the first refresh is at the switch: the run period starts with a full 100 ms.

**Main loop** (run period): `board_clock_now_us`, `board_io_poll` and the gate do not wait.
`board_sense_sample` waits at most 2 ms per conversion (`OAMR_SENSE_CONVERSION_TIMEOUT_MS`) and gives
up at the first failure, so a failing ADC costs at most about 9 ms in a pass (2 ms conversion
timeout, 5 ms `ADC_STOP_CONVERSION_TIMEOUT` in `HAL_ADC_Stop`, adc.h:1254 and adc.c:3645, and 2 ms
disable); a good reading takes 1.09 ms. Both are inside the 45 ms stall budget, and a reading that
fails for 60 ms stops the refresh. There is no `HAL_Delay` and no `HAL_MAX_DELAY` anywhere in the
carried code.

## 7. What the owner has to regenerate or check in CubeMX

CubeMX was not run: the .ioc was edited as text and the generated code kept consistent by hand. The
full list of expected settings and of every hand edit, with file and USER CODE section, is in
[h723-cubemx-checklist](../bringup/h723-cubemx-checklist.md). The bench steps are in
[h723-first-power-up-checklist](../bringup/h723-first-power-up-checklist.md).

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
- **A front end**: the 3.6 kohm divider is far above the 170 ohm external impedance of DS13313
  Table 80; the 100 nF X7R at the ADC pin supplies the sampling charge (decided hardware, see the pin
  assignments, section 6).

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
debugger and the ADC readings with the real filter have not been
measured on hardware.

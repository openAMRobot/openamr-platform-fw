# Renode model of the H723 base controller

The Release ELF of the STM32H723 base controller runs in Renode 1.17.1 before it is flashed. It is the same
file in both places: the image has no Renode-specific code, flag or symbol, and every gap of the model is
handled in the platform description, in the script, in a test instrument or in the test. **Nothing here is
hardware or safety evidence.** The tests check the firmware's logic and its configuration against a model of the
chip; see "What the tests prove" below.

## Files

| File | Content |
|---|---|
| `tests/renode/platforms/stm32h723.repl` | the platform, derived from Renode v1.17.1 (e91f8232b77f) `stm32h7.repl`, `stm32h743.repl`, `nucleo_h753zi.repl` |
| `tests/renode/stm32h723.resc` | the machine: platform of the image under test, three CAN hubs with frame counters, the ELF, the instruction rate |
| `tests/renode/models/OamrPinMonitor.cs` | test instrument: records every change of the board's output pins (and four scratch words) |
| `tests/renode/models/OamrCanBusMonitor.cs` | test instrument: counts every frame sent on a CAN hub |
| `tests/renode/robot/oamr_boot.robot` | the boot tests |
| `tools/renode/gen_board_vars.py`, `oamr_board_dump.c` | board numbers from the firmware's own config headers: the platform for this build (HSE frequency, output wiring) and `board.json` |
| `tools/renode/check_h723_map.py` | checks the platform against RM0468 (and Zephyr, with `--zephyr-dir`); the table is in [renode-map-check](../hardware/stm32h723/renode-map-check.md) |
| `.github/workflows/firmware-renode-h723.yml` | builds both clock sources and runs the tests with antmicro/renode-test-action (pinned by commit, Renode pinned to the v1.17.1 commit) |

The platform's HSE frequency follows the build: `gen_board_vars.py --hse-source X3_25MHZ` (the CMake variable
`OAMR_HSE_SOURCE`; empty is the default 8 MHz ST-LINK MCO) compiles `oamr_board_dump.c` against
`Config/oamr_clock_config.h`, the header the firmware is built from, and writes `oamr_h723_board.repl`: the platform plus
`rcc: hseFrequency` and a pin monitor wired to every row of `OAMR_BOARD_OUTPUT_TABLE`. The tests also read the
CYCLE/MAKE pins, the PR and RLR of the watchdog, the debounce times and the contact sense from it, so a change in
the headers changes what is tested.

## Running it

On a Linux machine with Renode 1.17.1 (portable build) and the Arm GNU Toolchain 13.2.rel1:

```
cd boards/stm32/OpenAMRobot && cmake --preset Release && cmake --build --preset Release   # or Release-X3
export OAMR_ELF=$PWD/build/Release/OpenAMRobot.elf      # OAMR_HSE_SOURCE=X3_25MHZ for Release-X3
export OAMR_RENODE_OUT=$PWD/build/renode
renode-test tests/renode/robot/oamr_boot.robot
```

`renode-test` needs the Python packages of Renode's `tests/requirements.txt` (Robot Framework 6.1). The run prints
the SHA-256 of the ELF and puts it in the suite metadata of `robot_output.xml`. Five tests take about 25 s of
wall time on one slow core: the instruction rate is the variable `$mips` of the script (20 million per virtual
second), virtual time is exact for any value, and the boot takes about 37000 instructions. Timing rules in the tests
(watchdog, debounce) are in virtual time. The rate is **not** the speed of the chip: the first full sense pass of
the main loop takes about 154000 instructions, 7.7 ms here, against about 1.1 ms of ADC time on the device (the
45 ms stall budget and the 100 ms watchdog are far above both). A later test of the 50 ms E-stop budget must fix its
rate from a stated basis.

In CI the workflow builds the Release ELF with the toolchain tarball (SHA-256 checked, the one the build evidence
uses), then runs the suite twice with the action, once per clock source, on the files it just built; the Robot
output must name the SHA-256 of each ELF (a step checks it), and the artifact holds the ELFs, their SHA-256, and for
each run `robot_output.xml`, `log.html` and `report.html`.

## The tests

| Test | What it checks |
|---|---|
| Release Image Reaches The Main Loop At The Right Clock | The first pass of `board_loop_pass` has stamped its TIM13 time into the debouncer (read by the `debouncer` symbol, within 0.3 s of virtual time); `SystemCoreClock` is 192 MHz; `uwTick` advances one per virtual millisecond (so the clock tree the HAL programmed and the HSE of the platform agree); the loop's own microsecond clock follows virtual time; the debouncer holds the configured stable times at the offsets the other tests read |
| Outputs Stay Inactive From Reset Into The Main Loop | The pin monitor, on from the first instruction: CYCLE (PG0) and MAKE (PG1) have no rising edge, so also no glitch; every other output ends at its inactive level (IMU chip select high); IDR and ODR of PG0 and PG1 read low |
| IWDG1 Runs With The 100 Millisecond Setting | PR and RLR read back the configured run values; no reset in 0.5 s while the loop refreshes; a hook on the key register halts the CPU at the next reload, and the model watchdog must not fire before 98 ms and must have fired by 101 ms; the image boots again (`uwTick` restarts) and PG0, PG1 were never high through the reset |
| No FDCAN Frame Is Sent At Boot | A hub and a frame counter on each of the three FDCAN buses: no frame from reset through one second of main loop; a frame sent by another node on bus 1 is counted (the monitor is not blind) and bus 2 stays at 0 |
| Stop And Reset Inputs Are Unknown Then Debounced | The test sets every input level (Renode applies no pull-ups): unknown at the first pass, then low for the NC E-stops and high for RESET; a 3 ms press is not accepted, a 100 ms press is; the broken-wire case (input high, button not pressed) reads the same as pressed, on either channel and on both; RESET pressed reads low; EXTI edges are counted per input (4, 2, 2). The meaning "high is pressed" for an NC contact is the board config (`board.json`) and the host test of `dry_contact`; Renode shows the levels the firmware reads |

Negative controls (run locally; each is an image built from the same tree with one change, run through the same
suite): the 25 MHz image on the 8 MHz platform fails the clock and watchdog-rate tests; an image that sets PG0
and clears it again fails the output test (a one-instruction glitch is seen); an image that starts FDCAN1 and queues
one frame fails the silence test.

## Model gaps and how each is handled

| Gap | Effect | Handled in |
|---|---|---|
| Renode 1.16.1's H7 RCC had no PLL, so the HAL computed a wrong core clock and an `e2e_clock` hook was needed (PR #91) | not present in 1.17.1: the RCC model computes PLL1 P from HSE, DIVM, DIVN and DIVP and sets SysTick, DWT and the timer and UART clocks | the platform's HSE follows the build (generated file); the test compares the HAL tick with virtual time. The model ignores PLL1 Q (the FDCAN kernel clock), the VCO limits and the fractional divider (PLL1FRACEN and FRACN1 read back 0), and its ref1_ck range check never fires (map-check note 10), so those are checked by the host tests, not here. For the 25 MHz image (FRACN 6554) both the HAL and the model compute 5 MHz x 76 / 2 = 190 MHz instead of 192.000122 MHz (-1.04 %): the clock test compares SystemCoreClock with the named tolerance `FRACN_MODEL_TOLERANCE_PERCENT` (1.1 %, only when FRACN is not 0, and only after checking it is just wide enough); the tick-rate checks stay exact. A hook test checks the order of the PLL1 register writes (FRACN, PLL1FRACEN, PLL1ON) and the FRACR value |
| PWR flags the start-up waits for (ACTVOSRDY, VOSRDY, USB33RDY, DBP) | no regulator model | constants in a Python peripheral in the platform, same script as upstream (the stub that 1.16.1 needed in the script is in the upstream platform now) |
| IWDG reset flag not modelled | RCC_RSR (offset 0xD0) is not implemented: after a watchdog reset `board_reset_log` holds no cause. A reset also logs "No action for reset - macro oamr_h723.reset is not registered", which is harmless | not worked around. The decode of the flags is host-tested (`test_reset_cause`); a read hook that injects a flag would test the hook, not the hardware |
| No IDLE flag in the USART model | `STM32F7_USART` has IDLE as a tag only; the receive-until-idle path cannot be exercised | step 2.1 removed the use of idle detection: the UART receive path is the RXNE interrupt into a ring buffer, and `test_image_rules` fails if the IDLE flag or a receive-to-idle HAL call appears in the image sources |
| No circular DMA | `STM32DMA` has CIRC as a tag only | step 2.1 removed all DMA use from the image (no DMA stream, none circular, no half-transfer interrupt; `test_image_rules` checks the .ioc and the sources). DMA1 stays in the platform description only because the map check lists the whole address map |
| No ITM or SWO | the infrastructure has a DWT but no ITM model | none; the SWO console is a hardware item |
| FDCAN: no bit timing, no acknowledgement, no arbitration, no clock calibration unit (a tagged CCFG only), no error counters | a frame is accepted when it is written; bit rate, wiring and bus-off are first power-up items | MCAN model on the shared message RAM, as upstream; the silence test counts frames |
| GPIO: no pull-ups or pull-downs, no electrical levels, no alternate-function inputs | an input reads what the test drives, an undriven one reads low; the external pull-downs on CYCLE and MAKE are not modelled (the pins are low because the firmware drives them low) | the test drives every input explicitly; reset modes from RM0468 Table 90 |
| EXTI event mask registers (EMR) not implemented | warnings in the log | none needed |
| ADC: conversions complete at once, inputs are 0 V unless set, calibration flag is a tag | A and M read 0; no analog behaviour | the tests do not check A and M. ADC against a meter is a first power-up item |
| Option bytes (IWDG1_HW, TCM_AXI_SHARED, boot address) not modelled; the flash controller has the H743 register set; no flash timing or ECC | | the platform is the **factory-default** device (64 KB ITCM, 320 KB AXI; boot at 0x08000000, VTOR via `InitVectorTableOffset`); the first power-up checklist reads the option bytes |
| DBGMCU is plain memory | the debugger freeze of the watchdog has no effect | first power-up step 7 |
| Unmodelled but present on the chip: GPIOJ and K, TIM23 and TIM24, UART9, USART10, OCTOSPI, Ethernet MAC, USB, LTDC, SDMMC, HSEM, system memory | accesses are logged | none; the image does not touch them (Ethernet init is off: `OAMR_ETH_ENABLE` is 0) |
| MAKE and CYCLE | no model: the outputs are reserved and held low because the start-permission design may change (architecture under review) | the pin monitor only shows that they stay low |

Virtual time and wall time: with no peer that runs on the wall clock (no CAN emulator, no agent), virtual time
needs no throttling, which is why the 1.16.1 `e2e_throttle` is not ported. A later step that adds a wall-time
peer must decide again.

## What the tests prove

- The image, as built, boots on a model of the H723 to its main loop, with the clock tree its HAL programs consistent
  with the HSE source it was built for, for both clock sources.
- Its outputs, from the first instruction, never raise CYCLE or MAKE, also across a watchdog reset; the other
  outputs end inactive.
- The watchdog is configured with the run values and, in the model, refreshes in the loop and resets after the
  configured period when the loop stops.
- Nothing is sent on the CAN buses at boot, by a monitor that is shown to see frames.
- The input reads, the debounce and the unknown state behave as configured; the EXTI lines reach the CPU.

## What they do not prove

Any electrical or timing property of the real board: the oscillator, supply and reset behaviour, pin levels before
initialisation, real watchdog timing and tolerance (the LSI is 29.4 to 33.6 kHz), the option bytes, CAN bit timing
and wiring, ADC values, wheel direction, the E-stop chain, a micro-ROS session. Those are the first power-up
checklist ([h723-first-power-up-checklist](../bringup/h723-first-power-up-checklist.md)).

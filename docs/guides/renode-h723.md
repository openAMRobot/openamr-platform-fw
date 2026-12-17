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
| `tests/renode/stm32h723.resc` | the machine: platform of the image under test, three CAN hubs with frame counters, the ZLAC model on the CAN1 hub, the ELF, the instruction rate |
| `tests/renode/models/OamrPinMonitor.cs` | test instrument: records every change of the board's output pins (and four scratch words) |
| `tests/renode/models/OamrCanBusMonitor.cs` | test instrument: counts every frame sent on a CAN hub |
| `tests/renode/models/OamrCtl017Model.cs` | model of the CTL-017 lift node (CANopen node 0x10) on CAN3, made from the contract of openamr-upperbody-fw (permit rules, NMT, heartbeats, TPDO1, command admission), see "The CTL-017 model and the ArmStatus feeder" |
| `tests/renode/models/OamrArmFeeder.cs` | test instrument that stands in for the micro-ROS adapter and writes the ArmStatus host struct `arm_status_if` (lane H, Phase 3) |
| `tests/renode/robot/oamr_lift_permit.robot` | the lift permit, CTL-017 link and motion interlock tests (Phase 3), run on a release image and on the bench image |
| `tests/renode/models/OamrZlacModel.cs` | model of the ZLAC8015D V4.2 CANopen node on CAN1 (NMT, heartbeat, SDO server, CiA 402, PDOs, injections), see "The ZLAC8015D model" |
| `tests/renode/robot/oamr_boot.robot` | the boot tests |
| `tools/renode/gen_board_vars.py`, `oamr_board_dump.c` | board numbers from the firmware's own config headers: the platform for this build (HSE frequency, output wiring) and `board.json` |
| `tools/renode/check_h723_map.py` | checks the platform against RM0468 (and Zephyr, with `--zephyr-dir`); the table is in [renode-map-check](../hardware/stm32h723/renode-map-check.md) |
| `.github/workflows/firmware-renode-h723.yml` | builds both clock sources and the robot UART build (preset `Release-Robot`) and runs the tests on each with antmicro/renode-test-action (pinned by commit, Renode pinned to the v1.17.1 commit) |

The platform's HSE frequency follows the build: `gen_board_vars.py --hse-source X3_25MHZ` (the CMake variable
`OAMR_HSE_SOURCE`; empty is the default 8 MHz ST-LINK MCO) compiles `oamr_board_dump.c` against
`Config/oamr_clock_config.h`, the header the firmware is built from, and writes `oamr_h723_board.repl`: the platform plus
`rcc: hseFrequency` and a pin monitor wired to every row of `OAMR_BOARD_OUTPUT_TABLE`. The tests also read the
reserved output pins (PG0 and PG1), the PR and RLR of the watchdog and the input table from it, so a change in
the headers changes what is tested.

## Running it

On a Linux machine with Renode 1.17.1 (portable build) and the Arm GNU Toolchain 13.2.rel1:

```
cd boards/stm32/OpenAMRobot && cmake --preset Release && cmake --build --preset Release   # or Release-X3
export OAMR_ELF=$PWD/build/Release/OpenAMRobot.elf      # OAMR_HSE_SOURCE=X3_25MHZ for Release-X3
export OAMR_RENODE_OUT=$PWD/build/renode
# only if the image was built with non-default ZLAC settings (cmake -DOAMR_ZLAC_COMM_LOSS_MS=... -DOAMR_ZLAC_REGEN_3_DV=... -DOAMR_ZLAC_REGEN_4_DV=...):
# export OAMR_ZLAC_COMM_LOSS_MS=200 OAMR_ZLAC_REGEN_3_DV=300 OAMR_ZLAC_REGEN_4_DV=295
renode-test tests/renode/robot/oamr_boot.robot
```

`renode-test` needs the Python packages of Renode's `tests/requirements.txt` (Robot Framework 6.1). The run prints
the SHA-256 of the ELF and puts it in the suite metadata of `robot_output.xml`. A suite run takes about four minutes of
wall time per image on one slow core (the ZLAC tests run several seconds of virtual time each): the instruction rate is the variable `$mips` of the script (20 million per virtual
second), virtual time is exact for any value, and the boot takes about 37000 instructions. Timing rules in the tests
(watchdog, debounce) are in virtual time. The rate is **not** the speed of the chip: the first full sense pass of
the main loop takes about 154000 instructions, 7.7 ms here, against about 1.1 ms of ADC time on the device (the
45 ms stall budget and the 100 ms watchdog are far above both). A later test of the 50 ms Y32 stop budget (step 2.2) must fix its
rate from a stated basis.

In CI the workflow builds the Release ELF with the toolchain tarball (SHA-256 checked, the one the build evidence
uses), then runs the suite four times with the action, once per clock source and on the two robot UART images (UART9 at 115200 and at 921600), on the files it just built; the Robot
output must name the SHA-256 of each ELF (a step checks it), and the artifact holds the ELFs, their SHA-256, and for
each run `robot_output.xml`, `log.html` and `report.html`.

## The tests

| Test | What it checks |
|---|---|
| Release Image Reaches The Main Loop At The Right Clock | The first pass of `board_loop_pass` has stamped its TIM13 time into the A reading (`board_sense_t.time_us` of the `latest` symbol, within 0.3 s of virtual time); `SystemCoreClock` is 192 MHz (within the named tolerance for the fractional X3 image); `uwTick` advances one per virtual millisecond (so the clock tree the HAL programmed and the HSE of the platform agree); the loop's own microsecond clock follows virtual time |
| Outputs Stay Inactive From Reset Into The Main Loop | The pin monitor, on from the first instruction: the reserved outputs PG0 and PG1 have no rising edge, so also no glitch; every other output ends at its inactive level (IMU chip select high); IDR and ODR of PG0 and PG1 read low |
| IWDG1 Runs With The 100 Millisecond Setting | PR and RLR read back the configured run values; no reset in 0.5 s while the loop refreshes; a hook on the key register halts the CPU at the next reload, and the model watchdog must not fire before 98 ms and must have fired by 101 ms; the image boots again (`uwTick` restarts) and PG0, PG1 were never high through the reset |
| Only FDCAN1 Is Active At Boot | A hub and a frame counter on each of the three FDCAN buses, the ZLAC model silenced: FDCAN2 sends no frame from reset through one second of main loop, and FDCAN3 (the lift bus, started in Phase 3; the CTL-017 model silenced too) carries only the lift link frames, the heartbeat 0x701 and the permit 0x410, never a lift command or an SDO; every frame on FDCAN1 is an SDO upload request to node 1 (identifier 0x601, command 0x40) and their number is the firmware's own transmit counter (`can1_stats.tx_ok`); a frame sent by another node on bus 2 is counted (the monitor is not blind) and bus 3 stays at 0 |
| The Drive Boot Record Holds The Settings In Use | The symbol `board_drive_record`: magic, node, 2000h, the drive heartbeat period, the two regen thresholds and "rulings open" are the numbers of the build's own header (`board.json`); the CI image Release-Robot-921600 is built with non-default ZLAC settings (200 ms, 300 and 295) and the test compares them with what was given to CMake |
| A Drive That Does Not Answer Is Named And Never Enabled | The model silenced: after 3 s of virtual time the record is in the fault state "SDO timeout" naming an object, and nothing was written (no download, no NMT command, no controlword, no store); the enable is refused for four reasons |
| Boot Reaches Configured And Disabled With The Expected SDO Sequence | A factory model: the writes the model received are exactly the expected list (the PDO map, 2000h, 2027h:03/:04 from the header), each verified; the drive holds them; the drive's NMT is operational and CiA 402 stays in "switch on disabled" (statusword 0x0050); no write to 2010h or 6040h, no RPDO, no abort; the feedback PDOs run; FDCAN2 and FDCAN3 are silent |
| A Normal Boot Never Writes 2010h | The model's counter and log show no write to 2010h or 6040h through a boot and five more seconds; the firmware's guard counter is 0; the commissioning store function and its counter are not in the ELF |
| Wrong Value Of A Read-Back Object Keeps The Drive Disabled | Five rows (2030h:07, 2030h:08, 2030h:02, 2026h:03, 2026h:05): the model holds a wrong value, the boot stops with the fault "read-back mismatch" naming the object and the value read, the object keeps the wrong value (never written), the NMT start was not sent |
| Wrong Value Of A Written Object Is Written And Read Back | Wrong 2000h, 2027h:03/:04 and 1017h: all four are written to the drive's RAM and read back, and the boot reaches configured |
| An SDO Abort Keeps The Drive Disabled, An SDO Abort Of A Write Keeps The Drive Disabled | An injected abort of a read (0x06090030) and of a write (0x06010002): the fault "SDO abort" with the object and the abort code, no NMT start |
| A Write That The Drive Does Not Keep Keeps It Disabled, An Object That Is Never Answered Keeps The Drive Disabled | The drive acknowledges a write and keeps the old value: fault "verify" on that object; an object that never answers: fault "SDO timeout" on it; no NMT start |
| A Drive That Powers Up In Pre-Operational Is Configured, A Drive Whose Heartbeat Cannot Confirm Pre-Operational Is Refused | A drive in NMT pre-operational is configured with the same writes; a drive with no heartbeat (1017h = 0) or a slower one (500 ms) is refused with the fault "NMT not confirmed" before anything is written (the core's rule, docs/hardware/stm32h723/zlac-drive-path.md section 9) |
| A Drive That Restarts During The Boot Configuration Is Configured Again, A Drive That Restarts After The Configuration Is A Named Fault | A power cycle of the model 50 ms into the boot: the sequence starts again and reaches configured; after the configuration: fault "drive restarted", nothing written or started again, no controlword |
| ZLAC Heartbeat Loss Is Detected After Three Missed Periods | The model stops its heartbeat: 290 ms after the last one the drive is still alive; the fault "heartbeat lost" appears 300 to 320 ms after the last heartbeat (302 ms in the runs) |
| IMU INT1 Edges Are Counted By EXTI | The test drives PG12 (the only discrete input left; the E-stop and RESET contact inputs were removed with Architecture E): each of three edges reaches EXTI line 12, the NVIC and the firmware's HAL callback, and is counted. The Y32 input (PC8) has its own tests below |
| Y32 Contacts Start Unknown, Settle After The Debounce Time, And A Glitch Is Ignored | The test drives PC8 explicitly (`sysbus.gpioPortC OnGPIO 8`, from the board table) with the polarity of the firmware's header (`y32_closed_level` in `board.json`: the optocoupler pulls PC8 **low** when the safety contacts are closed). Contacts closed from the start: the debounced state (symbol `debouncer`: 0 unknown, 1 low, 2 high) is unknown in the first loop pass and at half the stable time, the state of "closed" after it; contacts opened: still "closed" at half the stable time, "open" after it; a closed pulse of half the stable time changes no state, adds no transition, adds one glitch and two EXTI edges (`edge_count`). The stable time is `OAMR_Y32_STABLE_US` (10 ms, accepted). The Y32 stop logic is step 2.2 and is not tested here |
| Y32 Open Contacts From The Start Never Read As Closed | PC8 driven to the "open" level from the first instruction: the debounced state is unknown, then "open", and is never the state of "closed" at any moment (the one-way rule of step 2.2 rests on it) |
| A Y32 Pin That Nobody Drives Is Not Modelled | Renode has neither a floating input nor a pull-up on a GPIO input: an undriven pin reads low whatever the firmware configured, which is "closed" with the optocoupler polarity, the **opposite** of the hardware (the pull-ups give "open" = stop). The test documents the model: unknown, then low after the stable time, no edge. The real fault cases are first power-up item 19 |
| The Selected UART Runs At The Build Setting Baud Rate | `USART_BRR` of the micro-ROS UART of the build equals the kernel clock divided by the baud rate (rounded as the HAL does): the generated 115200 for the default builds, the value `board_transport_init()` writes for the Release-Robot-921600 build (CMake cache variable `OAMR_MICROROS_UART_BAUD`) |
| Bytes Written Into The Selected UART Reach The Receive Ring Buffer | 100 bytes of a test pattern are written into the micro-ROS UART of the build (USART3 in the default images, UART9 in the Robot image, from `OAMR_MICROROS_UART`; `sysbus.usart3 WriteChar` or `sysbus.uart9 WriteChar`, queued by the model and delivered at the baud rate the firmware set); through the ELF symbols `uart_rx` and `rx_storage`: head 100, tail 0, received 100, overflow 0, no overrun, framing, noise or parity count, and the 100 bytes in the ring are the bytes sent, in order. The firmware has no hook for it |
| The Other UART Has No Receive Path In This Image | 50 bytes written into the micro-ROS UART that the build did not select (UART9 in the default images, USART3 in the Robot image): the ring stays empty and nothing is counted (both UARTs are initialised, only the selected one has the receive interrupt); then 20 bytes into the selected one arrive in order |
| A Burst Larger Than The Ring Is Counted And Never Overwrites Unread Bytes | 1500 bytes into the 1024-byte ring that nothing reads: 1024 kept (the first 1024 sent, unchanged), overflow 476, no UART error |
| A Battery Voltage Set On The Model ADC Is Read Back Within One Code | Renode 1.17.1 has a real ADC model for the H7 (`STM32H7_ADC`, `adc1` at 0x40022000, one RESD voltage source per channel, value = round(mV / Vref x (2^bits - 1)) at the resolution the firmware programs): **no custom model was needed**. The test sets the model's channel 15 (PA3, A) to what the 47 k / 3.9 k divider gives for 20, 24, 29, 29.2 and 0 V at the battery input (`sysbus.adc1 SetVoltage <microvolts at the pin> 15`), waits some 20 ms reading periods and reads the firmware's averaged `board_sense_t.a_mv` (the `latest` symbol): within one 12-bit code at the input (10.5 mV; the observed errors are 6, 10, 3, 3 and 0 mV), not saturated, no conversion failure, and the reading time advances. It checks the scaling and the averaging path, not the converter (the model has no noise) |

Negative controls (run locally; each is an image built from the same tree with one change, run through the same
suite): the 25 MHz image on the 8 MHz platform fails the clock and watchdog-rate tests; an image that sets PG0
and clears it again fails the output test (a one-instruction glitch is seen); an image that starts FDCAN1 and queues
one frame fails the silence test.

## Model gaps and how each is handled

| Gap | Effect | Handled in |
|---|---|---|
| Renode 1.16.1's H7 RCC had no PLL, so the HAL computed a wrong core clock and an `e2e_clock` hook was needed (PR #91) | not present in 1.17.1: the RCC model computes PLL1 P from HSE, DIVM, DIVN and DIVP and sets SysTick, DWT and the timer and UART clocks | the platform's HSE follows the build (generated file); the test compares the HAL tick with virtual time. The model ignores PLL1 Q (the FDCAN kernel clock), the VCO limits and the fractional divider (PLL1FRACEN and FRACN1 read back 0), and its ref1_ck range check never fires (map-check note 10), so those are checked by the host tests, not here. For the 25 MHz image (DIVM 2, DIVN 30, FRACN 5898) both the HAL and the model compute 12.5 MHz x 30 / 2 = 187.5 MHz instead of 191.999816 MHz (-2.34 %): the clock test compares SystemCoreClock with a tolerance that it computes from the board numbers (the smallest value that covers that omission, only when FRACN is not 0); the tick-rate checks stay exact. A hook test checks the order of the PLL1 register writes (FRACN, PLL1FRACEN, PLL1ON) and the FRACR value |
| PWR flags the start-up waits for (ACTVOSRDY, VOSRDY, USB33RDY, DBP) | no regulator model | constants in a Python peripheral in the platform, same script as upstream (the stub that 1.16.1 needed in the script is in the upstream platform now) |
| IWDG reset flag not modelled | RCC_RSR (offset 0xD0) is not implemented: after a watchdog reset `board_reset_log` holds no cause. A reset also logs "No action for reset - macro oamr_h723.reset is not registered", which is harmless | not worked around. The decode of the flags is host-tested (`test_reset_cause`); a read hook that injects a flag would test the hook, not the hardware |
| No IDLE flag in the USART model | `STM32F7_USART` has IDLE as a tag only; the receive-until-idle path cannot be exercised | step 2.1 removed the use of idle detection: the UART receive path is the RXNE interrupt into a ring buffer, and `test_image_rules` fails if the IDLE flag or a receive-to-idle HAL call appears in the image sources |
| No circular DMA | `STM32DMA` has CIRC as a tag only | step 2.1 removed all DMA use from the image (no DMA stream, none circular, no half-transfer interrupt; `test_image_rules` checks the .ioc and the sources). DMA1 stays in the platform description only because the map check lists the whole address map |
| No ITM or SWO | the infrastructure has a DWT but no ITM model | none; the SWO console is a hardware item |
| FDCAN: no bit timing, no acknowledgement, no arbitration, no clock calibration unit (a tagged CCFG only), no error counters | a frame is accepted when it is written; bit rate, wiring and bus-off are first power-up items | MCAN model on the shared message RAM, as upstream; the silence test counts frames |
| GPIO: no pull-ups or pull-downs, no electrical levels, no alternate-function inputs | an input reads what the test drives, an undriven one reads low; an external pull-down on PG0 and PG1 is not modelled (the pins are low because the firmware drives them low) | the test drives every input explicitly; reset modes from RM0468 Table 90 |
| EXTI event mask registers (EMR) not implemented | warnings in the log | none needed |
| A floating input and a GPIO pull-up cannot be modelled (no electrical levels, no pull) | an undriven input reads low whatever the firmware configured; for Y32 (PC8 low = contacts closed) that is the opposite of the hardware | the Y32 tests drive the pin explicitly and one test documents what an undriven pin reads; the opto fault cases (LED open, wire break, pull-up missing) are first power-up item 19 |
| UART9 has no registration alias in the RCC model (the list in 1.17.1 stops at USART6, UART7, UART8) | UART9 is not held in reset and not gated by UART9EN (RCC_APB2ENR bit 6), so the firmware's clock enable for it is not checked by Renode | the platform registers it on the bus without the RCC (`stm32h723.repl`); the `.ioc`/MSP are checked by `test_uart9_robot_transport`; the clock enable is a first power-up item |
| ADC: conversions complete at once, inputs are 0 V unless set, calibration flag is a tag | A reads 0 unless a voltage is set; no noise, no settling, no sampling-time effect, no clamp | the test sets A explicitly; ADC against a meter is a first power-up item |
| Option bytes (IWDG1_HW, TCM_AXI_SHARED, boot address) not modelled; the flash controller has the H743 register set; no flash timing or ECC | | the platform is the **factory-default** device (64 KB ITCM, 320 KB AXI; boot at 0x08000000, VTOR via `InitVectorTableOffset`); the first power-up checklist reads the option bytes |
| DBGMCU is plain memory | the debugger freeze of the watchdog has no effect | first power-up step 7 |
| Unmodelled but present on the chip: GPIOJ and K, TIM23 and TIM24, USART10, OCTOSPI, Ethernet MAC, USB, LTDC, SDMMC, HSEM, system memory | accesses are logged | none; the image does not touch them (Ethernet init is off: `OAMR_ETH_ENABLE` is 0) |
| PG0 and PG1 | no model: the outputs are reserved and held low (Architecture E has no firmware-driven contactor control) | the pin monitor only shows that they stay low |

Virtual time and wall time: with no peer that runs on the wall clock (no CAN emulator, no agent), virtual time
needs no throttling, which is why the 1.16.1 `e2e_throttle` is not ported. A later step that adds a wall-time
peer must decide again.

## What the tests prove

- The image, as built, boots on a model of the H723 to its main loop, with the clock tree its HAL programs consistent
  with the HSE source it was built for, for both clock sources.
- Its outputs, from the first instruction, never raise the reserved outputs PG0 and PG1, also across a watchdog reset; the other
  outputs end inactive.
- The watchdog is configured with the run values and, in the model, refreshes in the loop and resets after the
  configured period when the loop stops.
- FDCAN2 sends nothing at boot, and FDCAN3 only the lift link's frames and never a lift command (RPDO1, RPDO2) or an SDO, by monitors that are shown to see frames; FDCAN1 sends only SDO read requests to the drive until
  the drive answers.
- Against the model of the ZLAC8015D (below): the boot configures the drive by exactly the expected writes to its RAM, reads them back,
  starts it and stays disabled; every failure (a wrong value, an abort, a write not kept, no answer, no heartbeat, a restart, a lost
  heartbeat) leaves it disabled with a named fault; no write to 2010h and no controlword ever reaches the drive.
- The EXTI line of the IMU INT1 input reaches the CPU and its edges are counted.
- A voltage set on the model's ADC channel of A is read back by the firmware, scaled through the divider and averaged, within
  one 12-bit code.
- Bytes written into the micro-ROS UART of the build (USART3 by default, UART9 in the Robot image) arrive in the receive ring buffer through the RXNE interrupt, in order; a burst larger than the
  ring is counted as an overflow and never overwrites unread bytes. (The model does not produce framing, noise or parity
  errors, and an overrun only if the interrupt is too slow; the error handling is host-tested, `test_uart_rx`.)

## What they do not prove

The ZLAC model is the know-how of the fw6 SIL emulator and the vendor routine, not a measurement of a drive: object sizes, the power-up state
and heartbeat, the answer latency, what 2000h counts as communication and what the drive does with a write of 2010h are assumptions (list in
the model's header and in docs/hardware/stm32h723/zlac-drive-path.md). The tests prove that the firmware does the right thing against a drive
that behaves like the model, not that the drive behaves like the model.

Any electrical or timing property of the real board: the oscillator, supply and reset behaviour, pin levels before
initialisation, real watchdog timing and tolerance (the LSI is 29.4 to 33.6 kHz), the option bytes, CAN bit timing
and wiring, ADC values, wheel direction, the Y32 stop chain, a micro-ROS session. Those are the first power-up
checklist ([h723-first-power-up-checklist](../bringup/h723-first-power-up-checklist.md)).

## The ZLAC8015D model

`tests/renode/models/OamrZlacModel.cs` is a Renode peripheral (`Miscellaneous.OamrZlacModel`, implements `ICAN`) declared in the generated board
platform as `zlac: Miscellaneous.OamrZlacModel @ sysbus` with the node number of the firmware's header, and attached to the CAN1 hub by the script
(`connector Connect sysbus.zlac can1hub`). It is a test instrument: it is not in the image and the image has no knowledge of it.

It models only what the board's backend uses: NMT (start, stop, pre-operational, reset), boot-up and heartbeat (1017h), an expedited SDO server over an
object dictionary with read-only and write-only objects, the CiA 402 state machine on 6040h/6041h, the velocity RPDO and the three feedback TPDOs as
the master maps them, a velocity ramp, 2000h as a link-loss timer and 2010h as a counted store. It answers one SDO request per virtual millisecond
and has no bus timing or arbitration. The port of the Python SIL emulator of the platform repository (`tools/can_sil/zlac8015d_emulator.py` and
`canopen_common.py`, branch fw/can-sil-clock-hook) is the source of the object list, the reduced controlword, the ramp, 2000h and 2010h and the
abort codes.

Test hooks (monitor commands, all virtual-time safe): `SetObject`, `SetPowerUpObject`, `AddObject`, `InjectAbort`, `InjectNoAnswer`, `IgnoreWrites`,
`Silence`, `HeartbeatOff`, `PowerCycle`, `InjectFault`, `PowerUpNmtOperational`; getters (printed in hex): `SdoLog`, the counters of SDO reads, writes
and aborts, `Writes2010`, `ControlwordWrites`, `Rpdo1Frames`, `NmtStarts`, `NmtPreOps`, `HeartbeatsSent`, `TpdoFrames`, the NMT and CiA 402 state,
`Statusword`, `GetObject`. The complete list is in the header of the file.

What it assumes, each a TODO(Evans) to settle on the real drive: the object sizes (2 bytes for 2000h, 1017h, 2026h, 2027h, 2030h, 6040h and 6041h), power-up in
NMT operational with a 100 ms heartbeat, an empty factory PDO map, the abort 0x06070010 for a download of the wrong size, the CiA 301 rules for the
PDO objects (strict, switchable), the answer latency, 2000h counted from any frame addressed to the node, 2010h = 1 stores the persistent objects.

In CI the image Release-Robot-921600 is built with non-default ZLAC settings; the other three images use the defaults. Reading the model's counters
from a test needs no firmware symbol.

## Planned for step 2.2 part B (not implemented)

Recorded here so that it is not lost; nothing below exists in the firmware or in Renode yet (the debounced Y32 level, on PC8, does exist since step 2.1;
what it means for motion does not).

**Y32 stop logic** (the PNOZ s3 Y32 semiconductor output on PC8; the decision record is
`docs/hardware/stm32h723/y32-and-robot-uart-proposal.md`; the hardwired stop of Architecture E, 7.17-K, never depends on it):

- Y32 open (PC8 high with the optocoupler) or unknown is a stop: the firmware sends the ZLAC disable frames within 50 ms of the Y32 change, debounce
  included, and blocks motion.
- After a stop, motion needs a fresh, deliberate enable from the host. "Y32 high for 2 s" is **not** an enable.
- A lost or implausible Y32 inhibits motion and never affects the hardwired stop.
- The Renode test of the stop builds on the Y32 debounce tests above and the ZLAC model, with the instruction rate fixed from a stated basis (a slower
  CPU than the real one is the conservative case for a time budget).
- Arm poses and the lift permit: STOWED only (OD-6); CARRY is future work, and the CARRY limits stay named but unused parameters.

**Other buses**: the battery management system on FDCAN2 is a later step; the bus stays silent until then. The lift node on FDCAN3 is Phase 3 (below).

## The CTL-017 model and the ArmStatus feeder (Phase 3, lane H)

`tests/renode/models/OamrCtl017Model.cs` (`Miscellaneous.OamrCtl017Model`, `ICAN`) is declared in the generated board platform on the node number of the firmware's header and attached to the CAN3 hub by the
script, as the ZLAC model is on CAN1. It is **a model made from the contract documents** of openamr-upperbody-fw (branch `night-shift/fw9-lift-motion-fix2-2026-12-16`, `docs/ctl017_permit_contract.md`,
`docs/ctl017_object_dictionary.md`, `docs/safety/lift-motion.md`; the header of the file names the blob and the section of each behaviour), not CTL-017's firmware. It models: the boot-up message and PRE-OPERATIONAL, NMT
start/stop/pre-operational/reset, its heartbeat (100 ms) and the consumer of the base's heartbeat (300 ms, EMCY 0x8130 on the timeout); TPDO1 on change and every 100 ms with a status counter that restarts at 0 at node start,
TPDO2; the permit RPDO3 (0x410) with the rules 1 to 11 of lift-motion 4.2 and the stale rule of 200 ms (0x1402:05) on its own clock; and the admission of STOP and MOVE_TO_STOP (cmd_result 0x80 without a permit, 12 without
the heartbeat, 5 busy, 1 bad stop), a move of a configurable length that stops at once when the permit is lost. Options: `Silence`, `HeartbeatOff`, `StopAnswering`, `DropPermitFrames`, `PowerCycle`, `InjectFrame`,
`InjectPermit`, `InjectWrongSessionPermit`; getters for every counter and `PermitLog` ("ms:flag:boot:seq:reason:refreshed;" per frame, on the model's own clock). A reset of the base controller's machine does not reset it
(it is another board); `PowerCycle` does. It is a test instrument: not in the image, and the image has no knowledge of it. What it does not model: homing, fault clearing, SDO, the lift's electronics.

`tests/renode/models/OamrArmFeeder.cs` writes the 17-word ArmStatus struct `arm_status_if` through the bus, payload first and update counter last, every N ms of virtual time, with settable pose, motion, health, session and a way to stop
(the messages go stale) or to send a wrong session. `oamr_boot.robot` starts it in `Create Board` (every test of that file that moves the base needs fresh STOWED arms since the interlock exists); the lift permit tests control it.
`OamrCanBusMonitor` has a new getter `IdCounts` (the count per identifier over the whole run).

`oamr_lift_permit.robot` runs on a deploy image built with the bring-up test values (the motion tests need a geometry) and on the Bench-NoArms image; tests that belong to the other profile skip.

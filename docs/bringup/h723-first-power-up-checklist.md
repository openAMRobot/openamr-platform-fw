# H723 base controller: first power-up checklist

There are no separate bench test sessions. Every release is tested in Renode first (docs/guides/renode-h723.md),
and the exact same release ELF is then flashed on the robot. This list is the one short **first power-up
session**: it covers only what Renode cannot prove (the real clock source, the CAN wiring and bit rate, the
direction and scaling of the wheels, the Y32 stop chain, the ADC against a meter, the real watchdog and the option
bytes, a micro-ROS soak). Nothing in this list has been done: the firmware has only been built, host-tested and
run in Renode. Parameters named here are in `boards/stm32/OpenAMRobot/Config/oamr_board_config.h` and
`oamr_clock_config.h`. Use the **Debug** preset where a step says Debug (it has the debug-only hooks, which are
not in Release), the **Release** preset for everything else. The architecture and arithmetic behind each step are in
[h723-phase1-baseline](../architecture/h723-phase1-baseline.md).

Record the date, the commit, the preset, the SHA-256 of the ELF that was flashed (it must be the one the Renode
run of the same release reported), the tool and the result of each step.

## What Renode has already shown (model only)

The Renode boot tests (`tests/renode/robot/oamr_boot.robot`) run the Release ELF and check, on a model: the main
loop is reached with SYSCLK 192 MHz and a 1 ms HAL tick; the reserved outputs PG0 and PG1 never go high from the first
instruction, also not through a watchdog reset, and every other output ends at its inactive level; IWDG1 holds the
configured 100 ms setting and resets the machine about 100 ms after the last refresh; no frame is sent on any FDCAN
bus at boot; EXTI edges of the IMU INT1 line are counted; bytes written into USART3 reach the receive ring buffer; a voltage set on the model ADC
channel of A (20, 24, 29 V) is read back within one 12-bit code. A model does not see wiring, real clocks, supply behaviour or
analog values, so none of the steps below is skipped because of it. Where a step repeats something Renode did, the
step says what the hardware adds.

PG0 and PG1 stay **reserved outputs held low**. Architecture E (7.17-K) has a hardwired stop circuit and no
firmware-driven contactor control; the E-stop and RESET contact inputs are gone, and the PNOZ s3 Y32 diagnostic input is
only proposed (docs/hardware/stm32h723/y32-and-robot-uart-proposal.md).

## Safety for the session

- Run with the drive and the contactors disconnected, or with nothing connected to PG0 and PG1 that can move or
  close, until steps 6 and 7 have passed.
- Keep the debugger detached for every step that measures a reset period or a timeout: the
  watchdog is frozen while the debugger halts the core.

## Checklist

| # | Step | How | Pass | Sets or checks |
|---|---|---|---|---|
| 1 | HSE on robot power | Power the robot from its own supply with the ST-LINK USB **unplugged**. Scope PH0 (the HSE input). Repeat with the ST-LINK USB plugged. | A clean 8 MHz (and the CAN buses work at 500/250 kbit/s once started). If the clock disappears without the ST-LINK, the 8 MHz source is the ST-LINK MCO and there is no other on the board as delivered (the crystal X3 is not provided, UM2407 section 7.5.1): the 25 MHz option is the way out (`docs/hardware/stm32h723/clock-source-x3.md`, platform-fw issue #67). Renode checks the PLL arithmetic of the build, not a real oscillator. | HSE source (UM2407 section 7.4, 7.5.1) |
| 2 | Option bytes: IWDG software mode and TCM/AXI sharing | Read the option bytes with the programmer: IWDG1_HW and TCM_AXI_SHARED[1:0] (FLASH_OPTSR2). | IWDG1_HW is not set (software watchdog, the factory default): the watchdog starts only where the firmware starts it. **TCM_AXI_SHARED is 00, the factory default: 64 KB ITCM and 320 KB AXI SRAM** (RM0468 Rev 3 section 2.4, Table 8 and the FLASH_OPTSR2_CUR description). The linker script (`RAM_D1` 320 KB, `ITCMRAM` 64 KB) and the Renode platform both assume it; with 01, 10 or 11 the AXI SRAM is 256, 192 or 128 KB and the memory map the image was checked against is not the device's. Renode does not model option bytes. | IWDG start, memory map |
| 3 | Init time | Debug build, run free (debugger attached but not halting), after boot read `board_debug_init_time_ms` (HAL ticks, 1 ms resolution). Do it for at least 10 boots, including cold starts and warm resets. | Record min, typical and max. Set `OAMR_IWDG_BOOT_TIMEOUT_MS` to 2 to 3 times the maximum (the estimate from the code is about 5 ms; 500 ms is kept until this is done) and rebuild; the static asserts must hold. | `OAMR_IWDG_BOOT_TIMEOUT_MS`, `OAMR_INIT_TIME_ESTIMATE_MS` |
| 4 | Boot period | Detached, make init hang: with robot power and the ST-LINK USB unplugged, if the HSE disappears (step 1), or hold PH0 low. The HSE wait times out, `Error_Handler` spins. Scope NRST. | NRST pulses every 476 to 544 ms. PG0 and PG1 stay low throughout (step 6). Afterwards attach the debugger and read `board_reset_log`: cause 4 (watchdog), unplanned 1. | boot period, reset log |
| 5 | Run period and the forced stall | Debug build, running. From the debugger write a non-zero value to `board_debug_stall_request` (do not halt). Scope NRST against the write, or watch `board_reset_log` after the reset. | The board resets 95 to 109 ms after the next loop pass starts; the next boot logs cause 4 (watchdog), unplanned 1, in `board_reset_log`. Without the request the board runs for at least 10 minutes with no reset. Check that Release has no hook: running `arm-none-eabi-nm` on the Release elf and searching its output for `board_debug` finds nothing. | run period, loop gate, debug-only hook |
| 6 | PG0 and PG1 stay low | Scope both reserved outputs through: power-up; the reset button; a watchdog reset (steps 4 and 5); programming and flashing; the debugger connecting, halting and resuming; a power dip. | Neither pin shows a rising edge at any moment, including the time before GPIO init. The external pull-down, if one is fitted (value TODO(Evans)), does the work before init; the internal pull-down and the data register do it afterwards. | reserved-output pull-downs, boot output states |
| 7 | IWDG freeze in the debugger | Halt the core at a breakpoint in the main loop for more than 10 s, then resume. | No reset while halted (`DBGMCU_APB4FZ1.IWDG1`); the loop continues after resume. | debugger freeze |
| 8 | A against a meter | Feed the A node (the battery voltage, PA3) with a bench supply at 20, 24 and 29 V, with a calibrated meter on the node. Read `board_sense_latest()` (the `latest` variable in `board_sense.c`) a few times at each voltage. | Record the error of A in mV at each voltage. TODO(Evans): the acceptance limit (the divider has 0.1 % resistors, 12-bit code 10.5 mV at the input). Also: VDDA/VREF+ measured (`OAMR_ADC_VREF_MV`). | `OAMR_ADC_VREF_MV`, scaling |
| 9 | Spread of A | Hold the A node at one voltage between 20 and 29 V and read A 100 times. | Record the spread (minimum and maximum). TODO(Evans): the limit; averaging N = 16 removes converter noise, not an offset. | `OAMR_SENSE_AVG_SAMPLES` |
| 10 | ADC front end | Step the A node from 0 to 24 V and back and watch `latest`. Check the parts: 100 nF X7R at the ADC pin, the diode clamp pair, the 0.1 % divider resistors. | The reading settles within about 2 ms (5 x 0.36 ms) and within one reading period (20 ms). No reading above the 3.3 V clamp. | RC filter, clamp |
| 11 | Y32 levels at the pin | When the Y32 input is approved and fitted: measure the GPIO pin with Y32 high (20 to 29.2 V on the PNOZ s3 output) and low (0.1 mA residual current). | High reads high, low reads low, and the clamp keeps the pin within its limit at 29.2 V; the divider constraints are in y32-and-robot-uart-proposal.md. TODO(Evans): resistor values and the Pilz output voltage. | Y32 divider |
| 12 | Y32 contact bounce | When the Y32 input exists: scope Y32 at the pin while the safety contacts open and close 20 times. | Record the longest bounce; it sets the debounce time of the Y32 input (the portable debouncer, TODO(Evans)). A Y32 that is low or unknown is a stop. | Y32 debounce |
| 13 | EXTI edges | With the IMU connected, watch `board_io_edge_count` while INT1 toggles. | The count increases on both edges of IMU_INT1_IN. | EXTI wiring, NVIC (Renode counts every edge it is given) |
| 14 | Ethernet is off | Check that the board starts without the PHY clock being needed (no Ethernet cable) and that init takes the time of step 3. | No ETH init: `OAMR_ETH_ENABLE` is 0. | `OAMR_ETH_ENABLE` |
| 15 | CAN wiring and bit rate | When the CAN service exists (a later step): scope or analyse CAN1 (ZLAC8015D), CAN2 (Daly BMS) and CAN3 (lift node) at the transceivers with the controller started. | 500, 250 and 500 kbit/s with the sample point of `oamr_board_config.h`; the pin wiring as in `phase2-pins.md`. Renode has no bit timing: a frame is accepted when it is written. | `OAMR_FDCAN*_PRESCALER`, wiring |
| 16 | Wheel direction and scaling | When the drive path exists (a later step): command a small speed with the wheels off the ground and read the encoder counts and the sign. | The sign and the counts per revolution agree with the configured values. Not modelled in Renode (the drive models are a later step). | wheel direction, scaling |
| 17 | Y32 stop chain | When the Y32 stop logic exists (step 2.2): open the safety contacts with the drive enabled and scope Y32 and the first disable frame on CAN1. | The budget is 50 ms from the Y32 change, debounce included, to the first ZLAC disable frame. The hardwired stop does not depend on this. | Y32 stop budget |
| 18 | micro-ROS soak | When the transport exists (a later step): run the micro-ROS client on the robot for at least an hour. | No unplanned reset (`board_reset_log`), no missed refresh. | transport, loop time |

## After the session

1. Put the measured values into `oamr_board_config.h` (the parameters in the last column), keep the
   host tests and the contract test passing, and rebuild.
2. Record the results and the commit in `docs/bringup`.
3. Items that fail are open issues for the owner; none is hidden by changing a limit.
4. A fix goes into a new release: it runs in Renode first, and the same ELF is flashed.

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
bus at boot; EXTI edges of the IMU INT1 line are counted; bytes written into the micro-ROS UART (USART3 in the default images, UART9 in the robot image) reach the receive ring buffer, and
bytes written into the UART that was not selected do not; the Y32 input (PC8) is unknown at start, settles to its level after
the stable time and ignores a pulse shorter than it; a voltage set on the model ADC channel of A (20, 24, 29 V) is read back within one 12-bit code. A model does not see wiring, real clocks, supply behaviour or
analog values, so none of the steps below is skipped because of it. Where a step repeats something Renode did, the
step says what the hardware adds.

PG0 and PG1 stay **reserved outputs held low**. Architecture E (7.17-K) has a hardwired stop circuit and no
firmware-driven contactor control; the E-stop and RESET contact inputs are gone. The PNOZ s3 Y32 diagnostic input is read on PC8
and debounced (decision record: docs/hardware/stm32h723/y32-and-robot-uart-proposal.md); the Y32 **stop logic** is step 2.2.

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
| 11 | Y32 optocoupler levels | With the SFH617A-3 front end fitted (Y32 -> 4.7 kohm -> LED, 10 kohm across the LED, transistor to PC8, 10 kohm pull-up): with the PNOZ s3 supply at 20.4 V and at 26.4 V, measure the LED current (mA), the voltage at the Y32 terminal, and PC8 with the safety contacts closed (Y32 high) and open (Y32 off). | LED current about 4.0 mA at 20.4 V and 5.3 mA at 26.4 V (calculated, y32-and-robot-uart-proposal.md); **PC8 <= 0.4 V with the contacts closed** (VIL max 0.99 V) and **PC8 about 3.3 V with the contacts open** (VIH min 2.31 V). Record the Y32 terminal voltage under this load (the PNOZ s3 maximum internal drop is 5 V; the opto still works down to about 7.6 V). | Y32 front end, `OAMR_Y32_STABLE_US` |
| 12 | Y32 contact bounce | Scope PC8 while the safety contacts open and close 20 times. Then read `board_io_y32_contacts()` (the `debouncer` variable in `board_io.c`: electrical state 0 unknown, 1 low, 2 high; low = closed) and `board_io_edge_count` for Y32 through each change. | Record the longest bounce; it sets `OAMR_Y32_STABLE_US` (10 ms, accepted by the owner). The state follows the contacts (PC8 low = closed) and is unknown for the first stable time after reset; EXTI counts both edges. What open or unknown means for motion is step 2.2. | Y32 debounce |
| 13 | EXTI edges | With the IMU connected, watch `board_io_edge_count` while INT1 toggles. | The count increases on both edges of IMU_INT1_IN. | EXTI wiring, NVIC (Renode counts every edge it is given) |
| 14 | Ethernet is off | Check that the board starts without the PHY clock being needed (no Ethernet cable) and that init takes the time of step 3. | No ETH init: `OAMR_ETH_ENABLE` is 0. | `OAMR_ETH_ENABLE` |
| 15 | CAN wiring and bit rate | When the CAN service exists (a later step): scope or analyse CAN1 (ZLAC8015D), CAN2 (Daly BMS) and CAN3 (lift node) at the transceivers with the controller started. | 500, 250 and 500 kbit/s with the sample point of `oamr_board_config.h`; the pin wiring as in `phase2-pins.md`. Renode has no bit timing: a frame is accepted when it is written. | `OAMR_FDCAN*_PRESCALER`, wiring |
| 16 | Wheel direction and scaling | When the drive path exists (a later step): command a small speed with the wheels off the ground and read the encoder counts and the sign. | The sign and the counts per revolution agree with the configured values. Not modelled in Renode (the drive models are a later step). | wheel direction, scaling |
| 17 | Y32 stop chain | When the Y32 stop logic exists (step 2.2): open the safety contacts with the drive enabled and scope Y32 and the first disable frame on CAN1. | The budget is 50 ms from the Y32 change, debounce included, to the first ZLAC disable frame. The hardwired stop does not depend on this. | Y32 stop budget |
| 18 | micro-ROS soak | When the transport exists (a later step): run the micro-ROS client on the robot for at least an hour. | No unplanned reset (`board_reset_log`), no missed refresh. | transport, loop time |
| 19 | Y32 loop faults | Open Y32 -> LED wire: PC8 must read high. Remove the external 10 kohm pull-up (bench only): PC8 must still read high (the internal pull-up). Y32 off with the 0.1 mA residual current simulated (0.1 mA into the 4.7 kohm and LED || 10 kohm): PC8 >= 3.2 V. Measure the isolation between the PNOZ 0 V side and the STM32 ground. | All three read open (stop). The opto isolates the two sides; the SD-50B minus to pack minus bond is **not** a condition for this input any more (it was with the divider). PC8 shorted to ground and a shorted opto transistor read closed and cannot be detected (acceptable: Y32 is diagnostic only, the stop is hardwired). | Y32 fault cases |
| 20 | UART9 to the Jetson (the Robot image) | Flash the Release-Robot image (115200) or Release-Robot-921600 (the baud is the build setting `OAMR_MICROROS_UART_BAUD`). Before connecting: check the J8 signal levels with the Jetson running (UART1 enabled; the `VDD_UART` voltage is not given by Seeed, TODO(Evans)). Connect J8 pin 1 to ground, pin 2 (`UART1_RXD_3V3`, the Jetson RX) to PD15 and pin 3 (`UART1_TXD_3V3`, the Jetson TX) to PD14; leave pin 4 unconnected. Send bytes from `/dev/ttyTHS1` at the build baud, 8N1, and read `uart_rx` in the firmware; scope PD15. | 3.3 V logic on J8; the bytes sent arrive in the ring (head, received) with no error counted at the build baud; nothing arrives on a build that selected USART3. | UART9 wiring, `OAMR_MICROROS_UART_BAUD` |
| 21 | The X3 clock: fractional PLL | Only with the 25 MHz crystal X3 fitted (Release-X3): scope the PLL1 P output or MCO for lock and jitter; check the CAN bit rates. | Locks within 2 ms (the HAL wait); the long-term jitter is not specified in fractional mode for a 12.5 MHz input (DS13313 Table 39 gives the sigma-delta lock time from 8 MHz; the jitter in integer mode only): record it. -0.96 ppm is the setting's error against 384 MHz. | M2 N30 FRACN5898 |
| 22 | **Host task (not firmware): /dev/ttyTHS1 permanent** | On the Jetson: make the UART1 enable of the reComputer Robotics J8 header permanent (the Seeed wiki enables it with `gpioset --mode=time --sec=100 2 5=0`, which holds the line for 100 s only; the Seeed manual, section 7.15, says UART1_EN_3V3 must be enabled first), and the serial device `/dev/ttyTHS1` available to the micro-ROS agent at boot. | The device is there after a cold boot without a manual step. Owner: the host-side team, not this firmware. | Jetson UART1 enable |

## After the session

1. Put the measured values into `oamr_board_config.h` (the parameters in the last column), keep the
   host tests and the contract test passing, and rebuild.
2. Record the results and the commit in `docs/bringup`.
3. Items that fail are open issues for the owner; none is hidden by changing a limit.
4. A fix goes into a new release: it runs in Renode first, and the same ELF is flashed.

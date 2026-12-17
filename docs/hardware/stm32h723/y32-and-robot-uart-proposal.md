# Decision record: the robot micro-ROS UART (UART9) and the PNOZ s3 Y32 input (PC8)

**Status: approved by the owner and applied** (Phase 2, step 2.1 follow-up). The file keeps the name of the earlier
proposal so that existing links stay valid. What is in the firmware: UART9 on PD14 and PD15 (§Robot UART), the Y32 input
on PC8 with its debouncer (§Y32). **Not in the firmware: the Y32 stop logic**, which is step 2.2
(docs/guides/renode-h723.md, "Planned for step 2.2"). Architecture E (7.17-K) is assumed
(docs/hardware/stm32h723/phase2-pins.md); the hardwired stop never depends on anything here.

## Sources

| Short name | Document |
|---|---|
| DS13313 | STM32H723xE/G data sheet, Rev 5: Table 6 (I/O legend), Table 7 (pins), Table 8 (alternate functions), Table 9 (voltage limits), Table 10 (currents), Table 51 (I/O levels) |
| UM2407 | STM32H7 Nucleo-144 boards (MB1364) user manual, Rev 6: Tables 12 and 14 (USB pins, solder bridges), Tables 15 to 22 (connectors) |
| RM0468 | reference manual Rev 3: RCC (UART9 clock enable, USART1/6/9/10 kernel clock selection), SYSCFG_EXTICRx (section 12.4), Table 7 (UART9 base address), Table 140 (UART9 interrupt) |
| Seeed manual | Seeed Studio, "reComputer Robotics User Manual", V0.5 (2025-05-15), https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/8884/100001302.pdf |
| Seeed wiki | Seeed Studio wiki, "reComputer Robotics J401 Interfaces", https://wiki.seeedstudio.com/recomputer_jetson_robotics_j401_getting_started/ |
| Pilz | Pilz, PNOZ s3 operating manual 21395-EN-21 (2026-10), https://www.pilz.com/download/open/OM_PNOZ_s3_21395-EN-21.pdf (the editions -EN-18 to -EN-20 agree on every point used here) |

## Decisions

| Item | Decision (owner) | Where applied |
|---|---|---|
| Robot micro-ROS UART | **UART9**: RX **PD14**, TX **PD15**, AF11, Zio CN7-16 (D10) and CN7-18 (D9), no flow control, 115200 8N1 (the baud is the named parameter OAMR_MICROROS_UART_BAUD), 3.3 V logic | .ioc, `MX_UART9_Init`, MSP, `UART9_IRQHandler`, `OAMR_MICROROS_UART_ROBOT`, preset `Release-Robot` |
| Bench micro-ROS UART | unchanged: USART3 on PD8/PD9 (ST-LINK VCP); the default build | |
| Y32 input | **PC8** (CN8-2, D43), digital input, no internal pull, EXTI line 8 on both edges (counted only); the level is read and debounced in the main loop | .ioc, `Y32_IN`, `board_io`, `board_loop` |
| Y32 hardware | divider 33 kohm (top) and 4.7 kohm (bottom), 10 nF across the 4.7 kohm, BAV199 clamp to 3V3 for faults only | not in the firmware; recorded here and in the first power-up checklist |

## Robot UART

### Pins

| Item | Value | Source |
|---|---|---|
| instance | UART9 (UART4, 5, 7, 8 and USART2, 3, 6 are taken) | .ioc |
| RX / TX | **PD14** AF11 UART9_RX (CN7-16) / **PD15** AF11 UART9_TX (CN7-18) | DS13313 Table 8; UM2407 CN7 |
| I/O structure | both FT_h (5 V tolerant, high-speed low-voltage) | DS13313 Table 7, Table 6 |
| solder bridges, on-board parts | none on either pin; PD14 and PD15 were the old E-stop inputs and are free since Architecture E | UM2407 Table 14; MB1364 sheets 3 and 5 |
| flow control | none (RTS/CTS not wired). TODO(Evans) if the Jetson side must have one | |
| clock | APB2, `UART9EN` (RCC_APB2ENR bit 6); kernel clock USART16910SEL (default PCLK2) | RM0468 RCC |
| base address, interrupt | 0x40011800 (Table 7), UART9_IRQn 155 (Table 140); priority 5, 0 like the other UARTs | RM0468 |
| receive path | the same RXNE interrupt into the 1024-byte ring as USART3; both UARTs are initialised in every build, only the selected one has the receive interrupt and the ring (the other has none) | `board_transport.c`, `stm32h7xx_it.c` |

### Wiring to the Jetson (reComputer Robotics J4011)

The reComputer Robotics J4011 (Orin NX) carrier has **no 40-pin header** in its interface list (Seeed manual). The earlier
proposal wired to pins 8, 10 and 6 of the 40-pin header J10 of the classic reComputer J401: that does not apply to this
carrier and is corrected here. The serial port `/dev/ttyTHS1` of the Jetson is on the **UART GH 1.25 header J8** of the
power-supply board:

| Seeed manual, section 2.15 "UART GH-1.25 Header" (page 39), Table 29 | Signal | Meaning (as the manual gives it) | Connect to |
|---|---|---|---|
| J8 pin 1 | Ground | | board ground (common) |
| J8 pin 2 | `UART1_RXD_3V3` | Receive data: the Jetson's RX | **PD15** (UART9_TX of the H723) |
| J8 pin 3 | `UART1_TXD_3V3` | Transmit data: the Jetson's TX | **PD14** (UART9_RX of the H723) |
| J8 pin 4 | `VDD_UART` | Power | **do not connect** |

Crossed wiring: H723 TX (PD15) to the Jetson RX, H723 RX (PD14) from the Jetson TX, grounds common. J8 is the UART GH 1.25
header of Tables 5 and 6 (pages 13 and 14). The manual titles Table 29 "I2C GH-1.25 Pin Description -J8", which is a typo in
the manual (the table lists UART1 signals). The device name: the Seeed wiki, section "UART", tests this header with
`/dev/ttyTHS1` at 115200. The classic J401's 40-pin header J10 (pins 8, 10, 6 = UART1_TXD, UART1_RXD, GND) is also
`/dev/ttyTHS1` (Seeed AI Lab, "UART Serial Communication"; Seeed wiki, "J401 carrierboard Hardware Interfaces Usage"):
the same Jetson UART, a different connector.

- **Level:** the signal names carry `_3V3` and Seeed documents 3.3 V on its GPIO (wiki, "How to use 40-Pin GPIO on reComputer Jetson Boards"), so the two sides connect directly. **The voltage of the `VDD_UART` rail is not stated** in the manual: TODO(Evans) / first power-up item 20 (measure the signal level on J8 before connecting).
- **Enable:** the manual (section 7.15, page 64) says "you should enable UART1_EN_3V3 first" and gives no command; the wiki step 1 uses `gpioset --mode=time --sec=100 2 5=0`, which holds the line for 100 s only. TODO(Evans): how the enable is made permanent on the robot.
- **No pull-up or pull-down on the PD14 line**, and none external below 100 kohm (the reComputer Super manual describes TXB0108 level shifters with a weak drive; the J4011 manual does not say). With the Jetson off the RX line floats and the noise is counted as UART errors and dropped by the driver. TODO(Evans): an external pull-up of 100 kohm or more if that proves noisy.

### Alternatives that were rejected

- USART1 on PA9 and PA10: needs SB23 and SB24 off, kills the USB connector CN13, and both pins are "(boot)" pins (DS13313 Table 7).
- PB14 and PB15 (USART1 on AF4): LD3 and the ST-LINK USB pair. PG0 and PG1 (UART9 on AF11): the reserved outputs. USART10: every pin in use. PB6 and PB7: FDCAN2_TX and the VCP solder bridges.

## Y32 (PNOZ s3 semiconductor output)

### Pin

| Pin | Zio | I/O | EXTI | Other functions | Why |
|---|---|---|---|---|---|
| **PC8** | CN8-2 (D43) | FT_h, 5 V tolerant | **line 8** (EXTI9_5 vector) | TRACED1, TIM3_CH3, TIM8_CH3, USART6_CK, UART5_RTS, SDMMC1_D0 (none used; the Nucleo has no SD socket) | no solder bridge, no on-board part, not a boot or debug pin, EXTI line 8 is free (the only other line in use is 12, PG12) |

Sources: DS13313 Tables 6, 7 and 8; UM2407 Table 19 (PC8 is D43 on CN8 pin 2); SYSCFG_EXTICRx selects one port per line (RM0468
section 12.4).

### The owner's hardware, and the check of it

R1 = 33 kohm from Y32 to the pin, R2 = 4.7 kohm from the pin to ground, C = 10 nF across R2, a BAV199 clamp from the pin to
3V3 for faults only. k = R2 / (R1 + R2) = 4.7 / 37.7 = 0.12467. The PNOZ s3 supply is 24 V DC, -15 % / +10 %, i.e.
**20.4 to 26.4 V** (Pilz, "Technical details").

| Case | Y32 high | Pin voltage | Against |
|---|---|---|---|
| supply at its maximum | 26.4 V | **3.29 V** | at or below 3V3, so the clamp diode is reverse-biased (it conducts only above 3V3 plus a forward drop; with +/-1 % resistors the pin is at most 3.35 V, 50 mV above 3V3, still inside that drop); far below the pin limit min(VDD + 4.0 V, 6 V) (DS13313 Table 9) |
| nominal | 24 V | 2.99 V | |
| supply at its minimum | 20.4 V | **2.54 V** | VIH min 0.7 VDD = **2.31 V** (CMOS, DS13313 Table 51): margin 0.23 V; the "based on simulation" figure 0.47 VDD + 0.25 V = 1.80 V is met by 0.74 V |
| minimum, resistors +/-1 % in the worst direction | 20.4 V | 2.50 V | still above 2.31 V (margin 0.19 V) |
| VDD at its maximum 3.6 V | 20.4 V | 2.54 V | 0.7 VDD = 2.52 V: **marginal** (0.02 V), and 2.50 V with +/-1 % resistors is below it |
| Y32 low, residual current 0.1 mA | | 0.1 mA x 4.7 kohm = 0.47 V | VIL max 0.3 VDD = 0.99 V (0.4 VDD - 0.1 V = 1.22 V simulated): margin 0.52 V; the pin leakage (250 nA) adds about 1 mV |

- **Time constant:** the node sees R1 in parallel with R2 = 4.11 kohm, so tau = 4.11 kohm x 10 nF = **41 us** rising and, with Y32 off
  (R2 alone), 4.7 kohm x 10 nF = **47 us** falling; five time constants are 0.2 ms, far below one main-loop pass and below the
  debounce time. The capacitor is noise filtering, not timing.
- **Load on Y32:** 26.4 V / 37.7 kohm = **0.70 mA**, below its 20 mA rating.
- **No internal pull:** DS13313 Table 9 note 4: no internal pull-up or pull-down above 4 V; the divider is the only network.
- **Hysteresis** of the I/O is 250 mV (Table 51). Injected current on FT pins is limited to -5 / +0 mA (Table 10); the clamp is for faults only.
- A broken or disconnected Y32 wire reads low (R2 pulls the pin down), which is the safe reading.

DS13313 Table 51 is on pages 126 and 127 (VIH, VIL, hysteresis, leakage; 1500 nA maximum above VDD).

### What Pilz says (PNOZ s3 operating manual 21395-EN-21)

- **Polarity confirmed:** "Status indicators", OUT: "Safety contacts are closed and semiconductor output Y32 carries a high signal". High = contacts closed.
- "Technical details", semiconductor outputs: voltage 24 V, current 20 mA, residual current at "0" signal 0.1 mA, **maximum internal voltage drop 5 V**, lowest operating current 0 mA (DC-12). The supply is 24 V DC -15 % / +10 %.
- **Minimum load: none.** The lowest operating current is 0 mA, so 0.70 mA through 37.7 kohm is not below a minimum. The residual current is 0.1 mA.
- "Wiring": Y32 is an auxiliary output (for example for a display) and "should not be used for safety circuits"; this matches the design (diagnostic only). The manual also says to connect together the 0 V connections of all external power supplies (see the bonding item below).

**A point that does not contradict the divider but needs a measurement:** with a maximum internal drop of 5 V, Y32 "high" can be as low as 20.4 - 5 = 15.4 V at the full 20 mA load; the pin would then see 1.92 V, above the simulated VIH (1.80 V) but **below the CMOS VIH of 2.31 V**. At the actual 0.70 mA the drop is not stated. TODO(Evans): measure the Y32 high voltage with this divider at 20.4 V supply (first power-up item 11); if it is below about 18.5 V (2.31 V at the pin) the divider ratio needs a change.

### Bonding of the reference

Y32 is referenced to the 0 V of the PNOZ supply, the SD-50B minus rail (-V). The STM32 ground is the pack P-. **The SD-50B -V must be bonded to the pack P- at one point**; without the bond the divider's bottom resistor has no reference and the pin floats (first power-up item 19). One point only, so that the bond does not make a second return path for load current.

### Firmware

- `oamr_board_pins.h`: `Y32_IN`, PC8, pull NONE, EXTI both edges, signal `GPXTI8`. `.ioc`: `PC8` label `Y32_IN`, `GPIO_NOPULL`, `GPIO_MODE_IT_RISING_FALLING`, `NVIC.EXTI9_5_IRQn` 5, 0.
- `board_io`: one portable debouncer (starts "unknown"), `board_io_init/poll/reset`, `board_io_y32_state()` (HIGH = contacts closed). The loop polls it each pass, resets it on a clock discontinuity, and the inputs check is back in `OAMR_LOOP_REQUIRED_CHECKS`. EXTI only counts edges.
- `OAMR_Y32_STABLE_US` = 10 ms is a **placeholder, TODO(Evans)** (static asserts keep it below the sampling gap and below the 50 ms Y32 stop budget of step 2.2). The contact bounce measurement (first power-up item 12) sets it.
- **Not done (step 2.2):** low or unknown is a stop; the 50 ms budget; a fresh, deliberate enable.
- Renode: the tests drive PC8 explicitly (docs/guides/renode-h723.md); Renode cannot model a floating input (an undriven input reads low), which is why the bonding item is a hardware check.

## Pins in use and the conflict check

Both new functions use pins that Architecture E freed or that were never used. They do not touch PG0 and PG1 (reserved outputs), PG12 (IMU INT1,
EXTI12), PA3 (A), the sensor UARTs, USART3, FDCAN1 to 3, SPI4, SWD/JTAG/SWO, Ethernet RMII, the LEDs and B1, the HSE and LSE pins and the X3
solder bridges, the USB pins, or any solder bridge of UM2407 Table 14. `test_ioc_contract` compares the pins with the .ioc in both directions.

## Open items for the owner

1. TODO(Evans): the Y32 stable (debounce) time.
2. TODO(Evans): the Y32 high voltage under this divider at 20.4 V supply (the 5 V maximum internal drop).
3. TODO(Evans): the `VDD_UART` voltage of J8, how the UART1 enable is made permanent, flow control, and an external pull-up on the RX line.
4. TODO(Evans): the baud rate micro-ROS will use (115200 now).

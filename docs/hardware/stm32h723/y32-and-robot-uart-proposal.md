# Proposal: the robot micro-ROS USART and the PNOZ s3 Y32 input

**Status: a proposal. Nothing here is in `OpenAMRobot.ioc`, `main.c` or the pin table.** The owner approves
(or changes) each item first; the firmware then gets the .ioc entries, the init code and the contract-test rows in
one commit. Architecture E (7.17-K) is assumed (docs/hardware/stm32h723/phase2-pins.md).

Two items:

1. the UART that carries micro-ROS to the Jetson on the robot (section 2);
2. one GPIO that reads the PNOZ s3 Y32 semiconductor output, diagnostic only (section 3).

## 1. Sources and the pins already taken

| Short name | Document |
|---|---|
| DS13313 | STM32H723xE/G data sheet, Rev 5: Table 6 (I/O legend), Table 7 (pins), Table 8 (alternate functions), Table 9 (voltage limits), Table 10 (currents), Table 51 (I/O levels) |
| UM2407 | STM32H7 Nucleo-144 boards (MB1364) user manual, Rev 6: Tables 12 and 14 (USB pins, solder bridges), Tables 15 to 22 (connectors) |
| MB1364 | schematic MB1364-H723ZG-E01, 9 sheets (searched through the PDF text layer, which keeps net names but not the connector-pin association) |
| RM0468 | reference manual Rev 3: RCC (UART9 clock enable, USART1/6/9/10 kernel clock selection), SYSCFG_EXTICRx (section 12.4) |
| Seeed | public Seeed Studio documents for the reComputer J401 (URLs in section 2.4) |

**Pins in use or reserved** (every proposal below is checked against this list): PA0 and PC12, PF7 (unused sensor-UART TX
pins, released), PA1, PA2, PA7, PC1, PC4, PC5, PB13, PG11, PG13 (Ethernet RMII), PA3 (A, ADC1_INP15), PA13, PA14,
PA15, PB3, PB4 (SWD, JTAG, SWO), PB6 and PB12 (FDCAN2), PB8 (UART4_RX), PC6 and PC7 (USART6), PC14 and PC15 (LSE), PD0
and PD1 (FDCAN1), PD2 (UART5_RX), PD5 and PD6 (USART2), PD8 and PD9 (USART3, the bench micro-ROS UART), PD12 and PD13
(FDCAN3), PE0 and PE1 (UART8, LD2), PE2, PE3, PG2, PG3 (MB7060 triggers), PE11 to PE14 (IMU SPI4), PF6 (UART7_RX), PG0 and
PG1 (reserved outputs), PG12 (IMU INT1, EXTI12), PH0 (HSE), PB0 (LD1), PB14 (LD3, and the ST-LINK USB DM), PB15 (the
ST-LINK USB DP), PC13 (B1), PB1 (spare analog input), PA9 to PA12, PD10, PG7 (USB OTG_FS, section 2.3).
The X3 crystal solder bridges SB3, SB4, SB44, SB45 and SB46 (UM2407 section 7.5.1) belong to PH0/PH1 (PF0/PF1) and touch
none of the pins below.

**Pins that Architecture E freed:** PD14, PD15, PF3 (the old E-stop and RESET inputs) and PC0 (the old M divider
input). They are in their reset (analog) state and are on Zio connectors: PD14 is CN7-16 (D10), PD15 is CN7-18 (D9), PF3
is CN7-20 (D8), PC0 is CN9-3 (A1) (UM2407 Tables 18 and 20). In MB1364 the nets PD14, PD15 and PF3 appear only on the MCU
sheet (3) and the connector sheet (5): no on-board part is connected to them (UM2407 Table 14 lists no solder bridge for
them either).

## 2. The robot USART for micro-ROS

### 2.1 Preferred: UART9 on PD14 (RX) and PD15 (TX), no flow control

| Item | Value | Source |
|---|---|---|
| instance | **UART9** (not used by anything else; UART4, 5, 7, 8 and USART2, 3, 6 are taken) | .ioc |
| RX | **PD14**, AF11 (UART9_RX), CN7-16 (Zio D10) | DS13313 Table 8 (page 79); UM2407 CN7 |
| TX | **PD15**, AF11 (UART9_TX), CN7-18 (Zio D9) | DS13313 Table 8 (page 79); UM2407 CN7 |
| I/O structure | both FT_h: 5 V tolerant, high-speed low-voltage | DS13313 Table 7 (page 65), Table 6 |
| solder bridges, on-board parts | none on either pin | UM2407 Table 14; MB1364 sheets 3 and 5 only |
| other alternate functions on the pins | TIM4_CH3/CH4, UART8_CTS/RTS (AF8), FMC_D0/D1: none used by the firmware | DS13313 Table 8 |
| flow control | **none** (RTS/CTS not wired). micro-ROS over a serial transport frames its messages with a CRC and the receive ring counts what it drops, so a flow-control pair buys nothing now. TODO(Evans) if the Jetson side must have one | |
| clock | APB2 peripheral, `UART9EN` (RCC_APB2ENR bit 6); kernel clock selected by USART16910SEL (default rcc_pclk2) | RM0468 RCC |
| interrupt | `UART9_IRQn`, priority 5, 0 (the project convention), RXNE and error interrupts into the same ring as the bench UART | |
| no EXTI, no ADC | PD14 and PD15 are not EXTI lines in use | |

Wiring to the reComputer UART header (Seeed documents, section 2.4): header pin 8 (UART1_TXD, the Jetson's transmit)
to PD14 (UART9_RX); header pin 10 (UART1_RXD) from PD15 (UART9_TX); header pin 6 (ground) to the board ground. The
device on the Jetson is `/dev/ttyTHS1`.

### 2.2 Alternative: USART1 on PA9 (TX) and PA10 (RX)

| Item | Value | Source |
|---|---|---|
| instance | **USART1** | |
| TX / RX | **PA9** AF7 (USART1_TX) / **PA10** AF7 (USART1_RX); both FT_u | DS13313 Table 7 (page 65) |
| on the board | PA9 is the USB VBUS sense and PA10 the USB ID of the USB OTG_FS connector CN13 (UM2407 Tables 12 and 16). **SB23 and SB24 must be OFF** so that the pins are free GPIOs on the morpho connector CN12 (UM2407 Table 14: "PA9 is not connected to USB VBUS; PA9 is used as GPIO on the ST morpho connector (CN12)" and the same for PA10). With them OFF the pins are on the morpho connector only, not on the Zio connectors | UM2407 Tables 12 and 14 |
| caveats | DS13313 marks both as "(boot)": the system bootloader listens on USART1 (RX PA10) when BOOT0 is high; it matters only in system-memory boot. FT_u pins: above VDD + 0.3 V the internal pulls must be off (Table 51 note 7); at 3.3 V logic that is moot. A hardware change (two solder bridges) is needed, and the USB connector CN13 is then dead | DS13313 Table 7, Table 51 |
| flow control | none | |

Both options have the same logic level (3.3 V) and the same ring-buffer driver; the switch is the `OAMR_MICROROS_UART_ROBOT`
row of `oamr_board_config.h`, `board_transport.c` and the generated init.

### 2.3 What was checked for the USB pins, and what was rejected

- **USB pins PA9 to PA12, PD10, PG7** (reserved by Phase 1 for a USB CDC that is now dropped): the Nucleo connects PA9
  (VBUS) through SB23, PA10 (ID) through SB24, PA11 (DM) and PA12 (DP) through SB21 and SB22 (with SB16 and SB17 OFF) to
  the USB connector CN13, PD10 (power switch enable) through SB77 and PG7 (over-current alarm) through SB76 (UM2407
  Table 12, section 7.6.6). Each can be freed to the morpho connector by turning its bridge OFF. Of them only PA9/PA10 make
  a USART pair (USART1 AF7); PA11/PA12 are USART1_CTS/RTS (AF7) and not a TX/RX pair, so they are not proposed.
- **PB14 and PB15** (USART1 TX and RX on AF4): rejected, PB14 is LD3 and both are the ST-LINK USB device pair (UM2407
  Table 15 and section 7.6.1).
- **PG0 and PG1** (UART9 TX/RX on AF11): rejected, they are the reserved outputs.
- **USART10** (PE2 or PG12 for RX, PE3 or PG11 for TX): every pin is in use (MB7060 triggers, IMU INT1, Ethernet).
- **PB6 and PB7** (USART1 on AF7): PB6 is FDCAN2_TX; PB7 has solder bridges SB12, SB34, SB66 and SB68 shared with the
  LPUART1 virtual COM port and USART3 (UM2407 Table 11).

### 2.4 Logic level and the header

- The STM32 side is VDD = 3.3 V logic (FT pins, DS13313 Table 51: VIH min 0.7 VDD, VIL max 0.3 VDD).
- The reComputer J401 40-pin header is 3.3 V: "The voltage level per GPIO pin is 3.3V" (Seeed wiki, "How to use 40-Pin
  GPIO on reComputer Jetson Boards", https://wiki.seeedstudio.com/reComputer_Jetson_GPIO/); header pins 8 and 10 are
  UART1_TXD and UART1_RXD, pin 6 is ground (Seeed wiki, "Interfaces Usage",
  https://wiki.seeedstudio.com/J401_carrierboard_Hardware_Interfaces_Usage/); the UART is `/dev/ttyTHS1` (Seeed AI Lab,
  "UART Serial Communication"). The two sides connect directly. No level shifter is needed.
- The reComputer Super user manual says every header GPIO is level-shifted through a TXB0108 with a weak drive, and that an
  external pull-up there must be at least 100 kohm. So: **no pull-up or pull-down on the STM32 RX pin** (the internal pull-up
  is 30 to 50 kohm, DS13313 Table 51), and none external below 100 kohm. With the Jetson off the RX line floats, and the
  resulting noise is counted as UART errors and dropped by the driver (TODO(Evans): an external pull-up of 100 kohm or more
  if that proves noisy). The TXB0108 statement is from the reComputer Super manual; the J401 schematic also has a level-shifter
  stage on the header (signals named *_LS). Which reComputer model is on the robot is TODO(Evans).
- Baud rate: 115200 8N1 like the bench UART. TODO(Evans): the rate micro-ROS will use.

### 2.5 If approved: what changes

`.ioc`: UART9 asynchronous, 115200 8N1, TX/RX, no flow control; PD14 UART9_RX and PD15 UART9_TX (AF11), no pull; NVIC
UART9_IRQn 5, 0; `MX_UART9_Init`. Firmware: the ROBOT row of `OAMR_MICROROS_UART`, `UART9_IRQHandler` calling
`board_transport_uart_irq()`, the MSP for UART9 (clock, pins), the contract-test rows, the CubeMX checklist item, and a
Renode test with the same pattern as USART3, which needs UART9 added to the platform description first (it is on the list of
unmodelled peripherals in docs/guides/renode-h723.md; the address comes from RM0468 Table 7). The sensor UARTs keep their
no-receive state.

## 3. The PNOZ s3 Y32 input (diagnostic only)

Facts given by the owner: Y32 is a 24 V high-side semiconductor output, 20 mA maximum, 0.1 mA residual current at "0";
high means the safety contacts are closed; the firmware only reads it (the hardwired stop never depends on it). It is read
through a resistor divider and a clamp on one GPIO. The Pilz voltage specification of Y32 is **TODO(Evans)**; until it
is cited, the low end of "high" is the 20 V battery minimum and the high end is 29.2 V (full pack,
`OAMR_SENSE_PACK_FULL_MV`).

### 3.1 Pins

| | Pin | Zio | I/O | EXTI | Other functions | Why |
|---|---|---|---|---|---|---|
| **preferred** | **PC8** | CN8-2 (D43) | FT_h, 5 V tolerant | **line 8** (EXTI9_5 vector) | TRACED1, TIM3_CH3, TIM8_CH3, USART6_CK, UART5_RTS, SDMMC1_D0 (none used; the Nucleo has no SD socket) | no solder bridge, no on-board part, not a boot or debug pin, not a pin of the proposed UART, and EXTI line 8 is free |
| alternative | PF3 | CN7-20 (D8) | FT_ha (5 V tolerant, with the analog option) | line 3 (EXTI3 vector) | OCTOSPIM_P2_IO3, FMC_A3, TIM23_CH4; ADC3_INP5 | it was the RESET pin, so the harness position exists; **DS13313 Table 9 note 5: when an FT_a pin is used by an analog peripheral, the maximum VIN is 4 V** (not the case for a digital input, so the preferred pin avoids the question) |

Sources: DS13313 Table 7 (PC8 FT_h, PF3 FT_ha, FT is "5 V tolerant I/O" in Table 6) and Table 8; UM2407 Tables 18
and 19 for the connector positions (PC8 is D43 on CN8 pin 2, the SDMMC D0 position; PF3 is D8 on CN7 pin 20); MB1364 sheets 3
and 5 for the absence of on-board connections.
EXTI: SYSCFG_EXTICRx selects one port per line (RM0468 section 12.4); the only EXTI line in use is 12 (PG12, IMU INT1), so
line 8 and line 3 are both free. PB8 (UART4_RX) shares the line number 8 but is not an EXTI input.

### 3.2 Divider design constraints (no values chosen)

Let R1 be the resistor from Y32 to the pin, R2 the resistor from the pin to ground, k = R2 / (R1 + R2), VDD the
GPIO supply (3.3 V nominal) and Vmin, Vmax the lowest and highest voltage that Y32 gives for "high" (20 V and 29.2 V
until Pilz is cited). Tolerances of R1, R2 and VDD enter every inequality in the unfavourable direction.

1. **Logic high at the lowest voltage:** k x Vmin >= VIH (plus margin). DS13313 Table 51 and Figure 17 (pages 126 and 127):
   VIH min = 0.7 VDD (2.31 V at 3.3 V; the CMOS requirement), or 0.47 VDD + 0.25 V (1.80 V; "based on simulation").
2. **Stay below the pin limit at the highest voltage:** k x Vmax <= min(VDD + 4.0 V, 6 V) (DS13313 Table 9, page 88: input
   voltage on FT_xxx pins), and <= 5.5 V for the leakage figures of Table 51 (1500 nA maximum above VDD). Injected current
   on FT pins is limited to -5 / +0 mA (Table 10).
3. **Stay below the clamp as well:** the clamp must not conduct in normal operation, so the clamp's conduction voltage has
   to be above k x Vmax (with tolerance). **Consequence:** with the CMOS VIH of constraint 1 (k >= 0.7 VDD / Vmin = 0.1155
   at 3.3 V and 20 V) and a clamp to the 3.3 V rail (conducts near 3.6 to 3.9 V, k <= about 0.12 to 0.13 at 29.2 V), there is
   hardly a window (k between 0.1155 and about 0.123, which the resistor tolerances use up); either accept the relaxed VIH of constraint 1 (k >= 0.09), or use a clamp that starts above k x Vmax
   but below the 5.5 V of constraint 2 (for example a clamp in the 5 V class). The clamp part is TODO(Evans).
4. **The 0.1 mA residual at "0" reads low:** the residual current flows through R1 and R2, so the pin sits at about
   0.1 mA x R2, which must stay well below VIL max: VIL max = 0.3 VDD (0.99 V; the simulated figure is 0.4 VDD - 0.1 V =
   1.22 V). That bounds R2 to a few kilohm (R2 < 9.9 kohm before any margin) and, together with constraint 1, bounds R1.
   The pin leakage (250 nA, 1500 nA above VDD) adds at most a few millivolts there.
5. **Y32 load:** the current into the divider at Vmax is Vmax / (R1 + R2), which must stay below the 20 mA of Y32
   (R1 + R2 > 1.46 kohm at 29.2 V), and the load has to keep Y32 within whatever minimum load Pilz specifies (TODO(Evans)).
6. **A broken or disconnected Y32 wire reads low** (R2 pulls the pin down), which is the safe reading: Y32 low or unknown
   is a stop (step 2.2).
7. **Internal pull-up and pull-down: none.** DS13313 Table 9 note 4: to sustain more than 4 V on a pin the internal
   pull-up and pull-down must be disabled. A 30 to 50 kohm internal pull-down (Table 51) would sit in parallel with R2 and
   change k; an internal pull-up would drive current into the pin at "0" and fight constraint 4. The divider is the only
   network on the pin.
8. **Filter and surge:** a capacitor across R2 for noise, if any, sets the response time (it adds to the debounce time of the
   firmware's debouncer, TODO(Evans)); the surge protection of the 24 V side is the owner's design.

Left as **TODO(Evans)**: R1 and R2 and their tolerance, the clamp part, the Pilz Y32 output voltage and minimum load, the
capacitor, the debounce time.

### 3.3 Firmware, if approved

`.ioc`: the pin as GPIO input with an EXTI interrupt on both edges, no pull, label `Y32_IN`; `NVIC.EXTI9_5_IRQn` (or EXTI3)
at 5, 0. Firmware: the pin table row, `board_io` reading it into the portable debouncer (starts "unknown"; Y32 low or
unknown is a stop), the inputs check back in `OAMR_LOOP_REQUIRED_CHECKS`, the contract-test rows, and the Renode Y32 test that
replaces the removed contact-input test. The stop logic itself (50 ms budget, fresh enable, no auto resume) is step 2.2
(docs/guides/renode-h723.md, "Planned for step 2.2").

## 4. Conflict check

| Pin / resource | UART9 on PD14, PD15 (preferred) | USART1 on PA9, PA10 (alternative) | Y32 on PC8 (preferred) | Y32 on PF3 (alternative) |
|---|---|---|---|---|
| PG0, PG1 (reserved outputs) | no | no | no | no |
| PD14, PD15, PF3, PC0 (freed) | uses PD14, PD15 | no | no (PF3 only if chosen) | uses PF3 |
| PG12 (IMU INT1, EXTI12) | no | no | EXTI8, no clash | EXTI3, no clash |
| PA3 (A) and PB1 | no | no | no | no |
| sensor UARTs UART4, 5, 7, 8, USART2, 6 | different instance and pins | different | no | no |
| USART3 (bench, PD8, PD9) | different | different | no | no |
| FDCAN1, 2, 3 | no | no | no | no |
| SPI4 (PE11 to PE14) | no | no | no | no |
| SWD, JTAG, SWO (PA13, PA14, PA15, PB3, PB4) | no | no | no | no |
| Ethernet RMII (PA1, PA2, PA7, PC1, PC4, PC5, PB13, PG11, PG13) | no | no | no | no |
| LEDs, B1 (PB0, PE1, PB14, PC13) | no | no | no | no |
| HSE and LSE (PH0, PH1, PC14, PC15) and SB3, SB4, SB44, SB45, SB46 | no | no | no | no |
| USB pins | no | SB23 and SB24 OFF, CN13 dead | no | no |
| UM2407 solder bridge on the pin | none | SB23, SB24 | none | none |

## 5. Open questions for the owner

1. Approve the preferred pair (UART9 on PD14 and PD15, Y32 on PC8), choose the alternative, or name other pins.
2. TODO(Evans): the reComputer model on the robot and the level of its header (the public documents say 3.3 V).
3. TODO(Evans): flow control (none proposed), the baud rate, an external pull-up on the RX line.
4. TODO(Evans): the Y32 divider values, the clamp part, the Pilz Y32 voltage and minimum load, the filter capacitor and the
   debounce time.

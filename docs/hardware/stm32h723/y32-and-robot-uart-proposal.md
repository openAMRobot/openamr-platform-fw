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
| Robot micro-ROS UART | **UART9**: RX **PD14**, TX **PD15**, AF11, Zio CN7-16 (D10) and CN7-18 (D9), no flow control, 8N1; the baud is a **build setting** (CMake cache variable `OAMR_MICROROS_UART_BAUD` feeding the named parameter): 115200 for bring-up, 921600 planned once the link is stable (estimate: micro-ros-link-load.md), 3.3 V logic | .ioc, `MX_UART9_Init`, MSP, `UART9_IRQHandler`, `OAMR_MICROROS_UART_ROBOT`, preset `Release-Robot` |
| Bench micro-ROS UART | unchanged: USART3 on PD8/PD9 (ST-LINK VCP); the default build | |
| Y32 input | **PC8** (CN8-2, D43), digital input, **inverted** (PC8 low = Y32 high = contacts closed), internal pull-up on as a backup of the external 10 kohm, EXTI line 8 on both edges (counted only); the level is read and debounced in the main loop (10 ms, accepted). Polarity is the build constant `OAMR_Y32_CONTACTS_CLOSED_LEVEL` (0) | .ioc, `Y32_IN`, `board_io`, `board_loop` |
| Y32 hardware | optocoupler **Vishay SFH617A-3**: Y32 -> 4.7 kohm -> LED anode, 10 kohm across the LED, LED cathode -> PNOZ 0 V; the transistor pulls PC8 low; external 10 kohm pull-up to 3V3 (17 Dec; it replaces the 33 kohm / 4.7 kohm divider and the clamp) | not in the firmware; recorded here and in the first power-up checklist |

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

### The front end: an optocoupler (owner's decision of 17 Dec, replacing the divider)

**Part and circuit.** Vishay **SFH617A-3** (document 83740, Rev. 2.5, 18-Aug-2025, https://www.vishay.com/docs/83740/sfh617a.pdf).
Y32 -> 4.7 kohm -> LED anode; **10 kohm across the LED** (so that the 0.1 mA residual current of Y32 does not light it); LED cathode ->
PNOZ 0 V. The phototransistor emitter is at the STM32 ground and its collector pulls PC8 low; an external **10 kohm pull-up to 3V3**, and the
internal pull-up of PC8 as a backup. The opto isolates the PNOZ side from the STM32 side (isolation test voltage 5300 VRMS, data sheet).

**Polarity: inverted.** PC8 **low = Y32 high = safety contacts closed**. PC8 **high** = contacts open, or Y32 off, or a broken wire, or the opto
open. The polarity is the build constant `OAMR_Y32_CONTACTS_CLOSED_LEVEL` (default 0); `board_io_y32_contacts()` returns unknown, open or closed.
**The rule (step 2.2, not implemented here): open or unknown is a stop after the 10 ms debounce; closed never enables anything by itself;
a fresh firmware enable is still needed.**

**CTR bin, checked against the data sheet.** Evans gives 100 to 200 % at IF = 10 mA and at least 34 % at IF = 1 mA. SFH617A data sheet,
table "Current transfer ratio" (page 3): SFH617A-3, IF = 10 mA, VCE = 5 V: CTR 100 % min, 200 % max; IF = 1 mA, VCE = 5 V: 34 % min, 70 % max.
**Both numbers are confirmed.** Other data used (same document, "Electrical characteristics", page 2): VF at IF = 60 mA 1.35 V typ, 1.65 V max;
VCEsat at IF = 10 mA, IC = 2.5 mA 0.25 V typ, 0.4 V max; ICEO (SFH617A-3, VCE = 10 V) 5 nA typ, 100 nA max; absolute maximum: VR 6 V,
IF 60 mA (page 2). The forward-voltage curve is Fig. 4 (page 5, typical values) and the normalised CTR is Fig. 10 (page 6, typical values); the
data sheet says that typical values are for information only and are not part of the testing requirements.

**Evans's check (recorded).** At about 4 mA LED current the worst-case CTR gives at least 1.4 mA of collector current, against at most about
0.4 mA needed to pull PC8 down against the pull-ups: PC8 <= 0.4 V when Y32 is high.

**The same check, with the arithmetic and the sources.** LED current = (Vy32 - VLED) / 4.7 kohm - VLED / 10 kohm, with VLED from Fig. 4
(typical curves, solved for -55, 25 and 110 degC):

| Y32 high | series current | parallel (10 kohm) | **LED current** (-55 / 25 / 110 degC) | minimum IC at CTR 34 % (25 degC) |
|---|---|---|---|---|
| 26.4 V (supply maximum) | 5.37 mA | 0.12 mA | **5.22 / 5.26 / 5.29 mA** | 1.79 mA |
| 24 V | 4.86 mA | 0.12 mA | 4.71 / 4.75 / 4.78 mA | 1.62 mA |
| 20.4 V (supply minimum, -15 %) | 4.10 mA | 0.11 mA | **3.95 / 3.98 / 4.02 mA** (Evans: "about 4 mA") | **1.35 mA** (Evans: 1.4 mA, rounded) |
| 15.4 V (20.4 V less the 5 V maximum internal drop of Y32, Pilz) | 3.04 mA | 0.11 mA | 2.89 / 2.92 / 2.96 mA | 0.99 mA |

34 % is the minimum at IF = 1 mA, so it is a lower bound for every LED current above 1 mA (the 10 mA minimum is 100 %); the data sheet
does not guarantee a CTR at 4 mA, so the bound is conservative. The current through the 4.7 kohm and the LED at 26.4 V is 5.4 mA, below the
20 mA of Y32 (Pilz, "Technical details"); the resistor dissipates (5.37 mA)^2 x 4.7 kohm = 0.135 W (see the suggestions below).

**Current needed to pull PC8 down.** The pin is pulled up by the external 10 kohm and by the internal pull-up, which DS13313 Rev 5 Table 51
gives as 30 / 40 / 50 kohm (min / typ / max). At PC8 = 0.4 V: (3.3 - 0.4) V / 10 kohm + (3.3 - 0.4) V / 30 kohm = 0.29 + 0.097 = **0.39 mA**
(worst case, the 30 kohm internal pull-up); with VDD at its 3.6 V maximum, (3.6 - 0.4) V / 10 kohm + (3.6 - 0.4) V / 30 kohm = 0.43 mA.

**Margin.** 1.35 mA / 0.39 mA = **3.4** at the 20.4 V supply minimum; 0.99 mA / 0.43 mA = **2.3** even in the 15.4 V worst case, and the lowest
Y32 voltage that still gives 0.43 mA (IF = 0.43 / 0.34 = 1.26 mA) is about 1.1 V + 4.7 kohm x (1.26 + 0.11) mA = **7.6 V**. The 5 V maximum
internal drop of Y32, which was an open point with the divider, is no problem with the opto. VCEsat is specified at IF = 10 mA and IC = 2.5 mA
(CTR 25 %); here IC / IF is at most 0.1, deeper saturation, so **VOL <= 0.4 V** holds (the data sheet maximum). A temperature or ageing loss of the CTR
down to 29 % of the guaranteed minimum is still covered at 20.4 V (the margin is 3.4); Fig. 8 gives the temperature dependence, the data sheet gives
no ageing figure ("low CTR degradation" is a feature line only).

**Against the input levels (DS13313 Rev 5 Table 51, pages 126 and 127).** VIL max = 0.3 VDD = **0.99 V** (CMOS; 0.4 VDD - 0.1 V = 1.22 V from the
simulation): the margin of VOL = 0.4 V is **0.59 V**. With Y32 off the transistor is dark: ICEO <= 100 nA x 7.5 kohm (the two pull-ups in parallel) = 0.8 mV,
so PC8 sits at about VDD against VIH min 0.7 VDD = 2.31 V. The input hysteresis is 250 mV. DS13313 Table 9: the pin limit is not approached (the pin never
exceeds VDD).

**The 10 kohm across the LED, at the 0.1 mA residual current of Y32.** The residual current is the worst case "off" state. If the LED took none of it, the
voltage across the 10 kohm would be 0.1 mA x 10 kohm = **1.0 V**. SFH617A Fig. 4 (typical): VF at IF = 0.1 mA is **0.98 V at 25 degC** and 0.80 V at 110 degC
(1.14 V at -55 degC). So 1.0 V is **at the knee of the LED**: the LED takes part of the current. Solving the parallel circuit with the curve (below 0.1 mA
extrapolated with the slope of the curve): at 25 degC VLED = 0.88 V and the LED takes **12 uA** (88 uA through the 10 kohm); at 110 degC VLED = 0.72 V and the
LED takes 28 uA. Fig. 10 (typical): the normalised CTR at IF = 0.1 mA is at most 0.17 of the value at 10 mA, so CTR <= 0.17 x 200 % = 34 % at 0.1 mA and less below; the
collector current is then at most 34 % x 28 uA = **10 uA**. The collector current that would pull PC8 down to VIH (2.31 V) is (3.3 - 2.31) V / 7.5 kohm =
0.13 mA, so there is a margin of **more than 10** and PC8 stays above 3.2 V. **1.0 V therefore keeps the LED off in the sense that matters (PC8 reads open), but not
dark**: it is a weak, temperature-dependent glow, and the figures rest on typical curves.
**Suggestion for Evans (his values are unchanged): 4.7 kohm across the LED** would put 0.1 mA x 4.7 kohm = **0.47 V** across it, where the LED current is about 0.002 uA
at 25 degC and 0.4 uA at 110 degC (more than 1000 times less), at the cost of 0.12 mA of LED current (3.86 mA instead of 3.98 mA at 20.4 V, a CTR margin of 3.3
instead of 3.4). The 10 kohm is adequate by the numbers above; 4.7 kohm is margin, not a need.

**Other points for Evans, no value changed.** (1) The 4.7 kohm series resistor dissipates 0.135 W at 26.4 V: a 0.125 W part is overloaded, use 0.25 W or more. (2) VR of the LED is 6 V
(absolute maximum): in normal operation Y32 is positive with respect to the PNOZ 0 V and the LED is forward biased, but a miswire (reverse polarity) would put up to
26.4 V x 10 / 14.7 = 18 V across the LED in reverse; an anti-parallel small-signal diode across the LED would remove that risk. (3) The opto part number is now
recorded; the sourcing and the package option (DIP-4 or SMD, data sheet ordering information) are TODO(Evans).

**Fault cases.** Read as **open (stop)**: the opto LED open, a broken Y32 wire, Y32 off, the opto transistor open, the external pull-up missing (the internal pull-up keeps PC8
high). Read as **closed** and **not detectable by this input**: PC8 shorted to ground, a shorted opto transistor. That is acceptable because **Y32 is diagnostic only
and the stop is hardwired** (Architecture E, 7.17-K): the PNOZ s3 manual itself says that Y32 should not be used for safety circuits ("Wiring").

**Bonding.** With the divider, Y32 was referenced to the SD-50B minus rail and the bond to the pack minus mattered. **With the opto it does not**: the PNOZ side and the STM32
side are isolated, no common reference is needed for this input. (The PNOZ manual's advice to connect together the 0 V connections of all the external power supplies stays
a PNOZ wiring rule; it is no longer a condition for Y32.) First power-up item 19 checks the isolation instead.

### What Pilz says (PNOZ s3 operating manual 21395-EN-21)

- **Polarity confirmed:** "Status indicators", OUT: "Safety contacts are closed and semiconductor output Y32 carries a high signal". High = contacts closed.
- "Technical details", semiconductor outputs: voltage 24 V, current 20 mA, residual current at "0" signal 0.1 mA, **maximum internal voltage drop 5 V**, lowest operating current 0 mA (DC-12). The supply is 24 V DC -15 % / +10 %, 20.4 to 26.4 V.
- **Minimum load: none** (lowest operating current 0 mA); the opto loop draws 5.4 mA at 26.4 V.
- "Wiring": Y32 is an auxiliary output (for example for a display) and "should not be used for safety circuits".

### Firmware

- `oamr_board_pins.h`: `Y32_IN`, PC8, pull from `OAMR_Y32_PULL` (the internal pull-up for the default polarity), EXTI both edges, signal `GPXTI8`. `.ioc`: `PC8` label `Y32_IN`, `GPIO_PULLUP`, `GPIO_MODE_IT_RISING_FALLING`, `NVIC.EXTI9_5_IRQn` 5, 0.
- `board_io`: one portable debouncer (starts "unknown"), `board_io_init/poll/reset`, `board_io_y32_state()` (the electrical level) and `board_io_y32_contacts()` (unknown, open, closed). The loop polls it each pass, resets it on a clock discontinuity, and the inputs check is in `OAMR_LOOP_REQUIRED_CHECKS`. EXTI only counts edges.
- `OAMR_Y32_STABLE_US` = 10 ms, accepted by the owner (17 Dec); static asserts keep it below the sampling gap and below the 50 ms Y32 stop budget of step 2.2.
- **Not done (step 2.2):** open or unknown is a stop; the 50 ms budget; a fresh, deliberate enable.
- Renode: the tests drive PC8 explicitly with the polarity of the header (docs/guides/renode-h723.md). Renode models neither a floating input nor a pull-up: an undriven input reads low, which is "closed" with this polarity, the opposite of the hardware; a test documents it, and the real fault cases are first power-up items.

## Pins in use and the conflict check

Both new functions use pins that Architecture E freed or that were never used. They do not touch PG0 and PG1 (reserved outputs), PG12 (IMU INT1,
EXTI12), PA3 (A), the sensor UARTs, USART3, FDCAN1 to 3, SPI4, SWD/JTAG/SWO, Ethernet RMII, the LEDs and B1, the HSE and LSE pins and the X3
solder bridges, the USB pins, or any solder bridge of UM2407 Table 14. `test_ioc_contract` compares the pins with the .ioc in both directions.

## Open items for the owner

1. TODO(Evans): the sourcing and package of the SFH617A-3; the points in "Other points for Evans" (4.7 kohm across the LED as an option, a 0.25 W series resistor, an anti-parallel diode).
2. TODO(Evans): the `VDD_UART` voltage of J8, flow control, and an external pull-up on the RX line. Host side (not firmware): making `/dev/ttyTHS1` permanent on the Jetson (the UART1 enable); it is item 22 of the first power-up checklist.
3. TODO(Evans): the baud rate micro-ROS will use once the link is stable (115200 for bring-up, 921600 planned; the estimate is in micro-ros-link-load.md).

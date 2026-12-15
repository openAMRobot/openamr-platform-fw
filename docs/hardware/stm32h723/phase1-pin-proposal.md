# NUCLEO-H723ZG base controller: Phase 1 pin proposal (not applied)

**Status: proposal for the firmware owner's approval.** Nothing in this file is in
`OpenAMRobot.ioc`, `main.c` or the board config headers. Step 2 of Phase 1 adds the pins
that are approved. Every pin below is a candidate, not an assignment.

## 1. Sources

| Short name | Document | Used for |
|---|---|---|
| DS13313 | STM32H723xE/G datasheet, Rev 5 (May 2025) | Table 7 pin and ball descriptions (I/O structure, additional functions, ADC channels), Table 8 alternate functions, Table 38 LSI |
| UM2407 | NUCLEO-H723ZG user manual, Rev 6 | Tables 18-21 Zio connectors CN7-CN10, Table 22 morpho CN11/CN12, Table 14 solder bridges |
| MB1364 | NUCLEO 144 H7 LEGACY schematic, MB1364-H723ZG-E01 (16 Oct 2019), sheet 5 (connectors) | Net names on the Zio connectors; its text layer does not keep the connector-pin association, so the pin numbers below are taken from UM2407 |
| RM0468 | STM32H723/733/725/735/730 reference manual, Rev 3 | GPIO reset state (section 11.3.1, GPIOx_MODER reset value), SYSCFG_EXTICR1-4 (section 12.4.2 and following) |
| ISO121x | TI ISO1211/ISO1212 datasheet SLLSEY7G (Feb 2025) | Channel count, output behaviour |
| P-03 | Project decision log items 14, 22, 26, 29, 30 (A4) | Earlier safety and charging I/O plan (items 22, 29), IMU wiring (item 26) |
| 7.17-K | 7.17-K stop design (simple stop circuit rev D, Stage 1 rev C) and BOM lines WCH-001 to WCH-005, CTL-004, CTL-018, SAF-001/002/005, harness C39 | Which old signals are gone and which new ones exist |

## 2. Existing assignments (unchanged)

All of these are in the .ioc and are checked against `oamr_board_pins.h` by `test_ioc_contract`.
Connector references are UM2407 Rev 6 Tables 18-22; alternate functions are DS13313 Rev 5 Table 8.

| Function | GPIO | Connector pin |
|---|---|---|
| MB7060 front-left UART4 RX / (unused TX) | PB8 / PA0 | CN7-2 (D15) / CN10-29 (D32, SB75) |
| MB7060 front-right UART5 RX / (unused TX) | PD2 / PC12 | CN8-12 (D48) / CN8-10 (D47) |
| MB7060 rear-left UART7 RX / (unused TX) | PF6 / PF7 | CN10-11 (A8, SB54) / CN9-26 (D62) |
| MB7060 rear-right UART8 RX / TX (LD2) | PE0 / PE1 | CN10-33 (D34) / CN11-61 (morpho only) |
| MB7060 triggers FL, FR, RL, RR | PE2, PE3, PG2, PG3 | CN10-25 (D31; also CN9-14 via SB67), CN9-22 (D60), CN8-14 (D49), CN8-16 (D50) |
| TF-Luna front USART2 RX / TX | PD6 / PD5 | CN9-4 (D52) / CN9-6 (D53) |
| TF-Luna rear USART6 RX / TX | PC7 / PC6 | CN7-11 (D21) / CN7-1 (D16) |
| IMU SPI4 SCK, MISO, MOSI, CS | PE12, PE13, PE14, PE11 | CN10-26 (D39), CN10-10 (D3), CN10-8 (D4), CN10-6 (D5) |
| FDCAN1 RX / TX (ZLAC8015D, 500 kbit/s) | PD0 / PD1 | CN9-25 (D67) / CN9-27 (D66) |
| FDCAN2 RX / TX (Daly BMS, 250 kbit/s) | PB12 / PB6 | CN7-7 (D19) / CN10-14 (D1) |
| FDCAN3 RX / TX (CTL-017 lift, 500 kbit/s) | PD12 / PD13 | CN10-21 (D29) / CN10-19 (D28) |
| USART3 TX / RX (ST-LINK VCP, micro-ROS) | PD8 / PD9 | morpho CN12-10 / CN11-69; SB12, SB19 |
| Ethernet RMII (configured, not started) | PA1, PA2, PA7, PC1, PC4, PC5, PB13, PG11, PG13 | on-board LAN8742A |
| Debug | PA13, PA14 (SWD); PB3 (SWO, SB32) | on-board ST-LINK; PB3 is not yet configured as SWO in the .ioc |
| Clocks | PH0 (HSE, ST-LINK MCO), PC14/PC15 (LSE) | on-board |
| LEDs, button | PB0 LD1, PE1 LD2, PB14 LD3, PC13 B1 | on-board |

Correction to an earlier pin-map revision: the MB7060 front-left trigger on PE2 is on
**CN10 pin 25** (D31), not CN10 pin 23 (UM2407 Table 21: CN10-23 is D30, PD11). PE2 is also
wired to CN9-14 (D56) and the two are exclusive through SB67 (UM2407 Table 14 and the note
under Table 20).

## 3. What the 7.17-K design removes or changes

| Old signal (P-03 item 22) | 7.17-K evidence | Proposal |
|---|---|---|
| PNOZ Y32 enabled status (via ISO1212) | The safety relay line SAF-002 is "Not to buy" (removed in issue 7.16 for cost, not in this build); the isolated Y32 input module CTL-004 is "next cycle / not fitted". | **Remove** (Evans, 15 Dec). |
| KCHG coil output | Charge relay WCH-004 is not fitted; CTL-018 says "KCHG coil output no longer used". | **Remove** (Evans, 15 Dec). |
| TZBOT charger fault input | TZBOT WCM-500-24 set and receiver (WCH-001 to WCH-003) and its "start and fault lines to STM32" (WCH-005) are all "next cycle / not fitted". Charging is by the SB50 inlet and an off-board charger. P-03 item 29 / D-02..D-05 already says to expect no receiver on build 1. It belongs to the charging path, not the old stop circuit. | **Remove from the pin table now.** Keep the name `CHARGER_FAULT_IN` as a documented TBD (no GPIO reserved) in case a wireless receiver returns. |
| RESET lamp output (TPL7407L channel 1) | The low-side driver CTL-018 is not fitted ("RESET lamp output only" is its only remaining use), and RESET is a non-illuminated Schneider XB4BA31 pushbutton (SAF-005, Stage 1 rev C). There is no lamp to drive. | **Remove.** If a lamp is added later it is a new output and needs its own boot-off entry. |
| RESET button NC (direct GPIO) | In Stage 1 rev C the RESET NC block (ZBE102) is inside the hard-wired arming path, not on the controller. The controller gets a second NO contact: "RESET NO2 to H723 conditioned input, diagnostic only" (harness C39). | **Merge into one input**, `RESET_DIAG_IN` (below). Do not allocate a separate RESET NC pin. Contact polarity is NO2 (closed while pressed). |
| Base E-stop spare NO (direct GPIO) | Still wanted as a diagnostic (P-03 item 22). The contact schedule of the E-stop operators is still a HOLD (SAF-001-CB), so whether a spare contact exists is not settled. | **Keep as optional**, pin proposed below. |

## 4. ISO1212 channel count

TI ISO1211 is single-channel (SOIC-8) and ISO1212 is dual-channel (SSOP-16) (ISO121x
datasheet SLLSEY7G, features list). The 7.17-K design needs three isolated states: stop
channel 1, stop channel 2 and the RESET diagnostic contact. The earlier plan was one ISO1212
module with channel 1 on Y32 and channel 2 spare, so that module gives two channels and a
**third needs a second device**: two ISO1212 (four channels, one spare), or one ISO1212 plus
one ISO1211.

Two further points from the datasheet that affect the choice:

- The two channels of an ISO1212 have separate field-side grounds (FGND1, FGND2) but only
  functional isolation between them. The datasheet says "for systems requiring
  channel-to-channel isolation on the field side, use the ISO1211 device" (section 8, page 19).
  If stop channel 1 and 2 must stay isolated from each other (the stop design treats them as
  independent circuits), give each its own ISO1211 or put them on separate ISO1212 devices
  with only compatible circuits sharing a device.
- With both field inputs open the output goes low; with EN low the outputs are high-impedance;
  with VCC1 unpowered the output is undetermined (function table, page 18). Tie EN to VCC1
  and define "stop channel closed = high" so that a broken wire reads as a stop.

The dry RESET NO2 contact needs a wetting source because the ISO121x derives its field-side
power from the input pins; the source and resistor values are a hardware decision
(TODO(Evans)).

## 5. Proposed new pins

All candidates are on Zio connectors, have no solder bridge listed in UM2407 Table 14, are not
used in the `a6e371eb` .ioc and are not in the reserved list of the pin map (LEDs, button,
SWD/SWO, USART3, Ethernet, USB, clocks). DS13313 Table 7 gives each as a plain I/O. Pin
numbers are UM2407 Tables 18-21; alternate functions are listed only to show nothing in use
here competes for the pin.

| Signal | Dir | GPIO | Zio pin (UM2407) | DS13313 Table 7 / 8 notes | EXTI line | Solder bridge | Reset state |
|---|---|---|---|---|---|---|---|
| `CYCLE_OUT` (relay in the start path) | out | **PG0** | CN9-29 (D65) | FT_h, I/O; AF only OCTOSPIM_P2_IO4, UART9_RX, FMC_A10 | none | none | analog (not driven) until the boot code drives it **low** |
| `MAKE_OUT` (relay in the contactor pick-up path) | out | **PG1** | CN9-30 (D64) | TT_h, I/O; AF OCTOSPIM_P2_IO5, UART9_TX, FMC_A11; additional OPAMP2_VINM (not enabled) | none | none | analog until driven **low** |
| `STOP_CH1_IN` | in | **PD14** | CN7-16 (D10) | FT_h; AF TIM4_CH3, UART8_CTS, UART9_RX, FMC_D0 | 14 | none | analog until the input is configured |
| `STOP_CH2_IN` | in | **PD15** | CN7-18 (D9) | FT_h; AF TIM4_CH4 | 15 | none | as above |
| `RESET_DIAG_IN` (RESET NO2) | in | **PF3** | CN7-20 (D8) | FT_ha; AF OCTOSPIM_P2_IO3, FMC_A3, TIM23_CH4; additional ADC3_INP5 | 3 | none | as above |
| `CONTACTOR_FB_IN` (optional, TBD) | in | **PF9** | CN9-28 (D63) | FT_ha | 9 | none | as above |
| `ESTOP_SPARE_NO_IN` (optional) | in | **PF2** | CN9-17 (D70) | FT_h | 2 | none | as above |
| `IMU_INT1_IN` | in | **PG12** | CN10-2 (D7) | FT_h; AF includes ETH_MII_TXD1/ETH_RMII_TXD1, which this board does not use (its TXD1 is on PB13) | 12 | none | as above |
| `SENSE_A` (always-on bus) | ADC | **PA3** | CN9-1 (A0) | FT_ha; **ADC12_INP15** (ADC1 or ADC2 positive input 15); AF USART2_RX is marked "(boot)" for the system bootloader | n/a | none | analog (the reset state is already the right one) |
| `SENSE_M` (soft-start node) | ADC | **PC0** | CN9-3 (A1) | FT_ha; **ADC123_INP10** | n/a | none | analog |
| `SENSE_B` (motion bus, optional) | ADC | **PB1** | CN9-7 (A3) | FT_ha; **ADC12_INP5** | n/a | none | analog |

EXTI lines are chosen so that no two inputs share a line number: SYSCFG_EXTICRx selects
exactly one port for each line number (RM0468 Rev 3, section 12.4.2-12.4.5, pages 530-531),
so two inputs on pin number 14, for example PD14 and PG14, could not both be interrupt
sources. Lines used: 2, 3, 9, 12, 14, 15. The existing .ioc configures no EXTI. The four
digital inputs other than IMU INT1 can also be polled; the line numbers are reserved so
that an interrupt can be added without moving a wire.

Reset state: GPIOx_MODER resets to 0xFFFFFFFF (analog) for ports other than A and B, and
"during and just after reset ... most of the I/O ports are configured in analog mode"
(RM0468 Rev 3, section 11.3.1 and 11.4.1). An IWDG, software or pin reset returns the
pins to that state until the boot code runs.

**CYCLE and MAKE are not driven for the first part of every start-up, and again on every
watchdog reset.** Each of them drives a small relay, so the hardware must make "undriven"
mean "relay off". TODO(Evans): choose and fit an external pull-down on each output (or a
driver whose input defaults to inactive); no part or value is proposed here. After reset
the firmware writes the inactive level in the data register before it makes the pin an
output (`board_boot_safe_outputs`), so there is no glitch at the transition. The active
level is "high = relay energised" in this proposal; TODO(Evans) confirm against the relay
driver.

### ADC sense scaling (47 kohm / 3.9 kohm)

| Quantity | Value |
|---|---|
| Ratio | 3.9 / 50.9 = 0.076621 |
| Full-scale input at 3.3 V reference | 3.3 x 50.9 / 3.9 = 43.069 V |
| ADC pin voltage at 27.6 V (charger CV) | 27.6 x 0.076621 = 2.1147 V (code 41997 of 65535 at 16 bit) |
| At 20.0 V / 29.2 V | 1.532 V / 2.237 V |
| Source resistance seen by the ADC | 47 k in parallel with 3.9 k = 3.60 kohm |

The 3.60 kohm source impedance is a sampling-time question for the ADC (DS13313 ADC
characteristics) that this phase does not settle; TODO(Evans) when the ADC is initialised in
Step 2.

Why these ADC pins: on the 144-pin package the pins that UM2407 calls A2 (PC3) and A4 (PC2)
are the analog-only pins **PC3_C** and **PC2_C** (DS13313 Table 7, LQFP144 pins 29 and 28:
ADC3_INP1, ADC3_INP0), connected to PC3/PC2 only through the SYSCFG analog switch (DS13313,
"Analog switch between ports Pxy_C and Pxy"), so they are not used. A4/A5 also move between
I2C and ADC through SB53/SB55/SB60/SB62 (UM2407 Table 14), and A5 would share PB8 with the
MB7060 UART4 RX. A6 to A8 (PF4, PF5, PF6) depend on SB37/SB38/SB48/SB49/SB50/SB54, and PF6
is UART7 RX. A0, A1 and A3 have no bridge.

## 6. Rejected candidates

| Pin | Reason |
|---|---|
| PA0, PB0, PB14, PC13, PE1 | LED, user button, UART4_TX runtime exception (SB75, SB58, SB51) |
| PA13, PA14, PA15, PB3, PB4 | SWD, JTAG, SWO (SB32) |
| PD8, PD9 | USART3 on the ST-LINK VCP (SB12, SB19) |
| PA1, PA2, PA7, PC1, PC4, PC5, PB13, PG11, PG13 | Ethernet RMII (SB57, SB64, SB72, SB36, SB29, JP6, SB27, SB30, SB31) |
| PA9-PA12, PG7, PD10 | USB OTG FS |
| PE4, PE5, PG14 | Trace pins (TRACED1, TRACED2, TRACED1); kept free so parallel trace stays possible |
| PE6 (SB71/SB73), PE9 (SB28/SB70), PE2, PB2/PG6 (QSPI, SB63/SB59) | solder-bridge selected or already used |
| PF0, PF1 | main-clock solder bridges SB44/SB46 and fw6 Option B encoder candidates |
| PD3, PD4, PD7 | USART2 CTS/RTS/CK on the same connector as the TF-Luna UART; not needed, left free |
| PG6, PE7 | earlier IMU INT1 suggestions: QSPI_CS (SB59) and TIM1_ETR; not used |
| PC2/PC3, PF10/PB8/PB9, PF4/PF5/PF6 | see the ADC note above |
| PC8-PC11 | SDMMC nets on CN8; usable, left as spares |

## 7. Open items for the owner

1. Approve or change the pins in section 5 (Step 2 starts from that answer).
2. Hardware: pull-down (or defaulting driver) on CYCLE and MAKE; wetting source and
   resistors for the ISO1211/ISO1212 inputs; device count and channel isolation (section 4).
3. Whether B (motion bus) is sensed (`SENSE_B`) in addition to A and M: the Stage 1 rev C
   release rule is a difference between M and B.
4. Whether a base E-stop spare NO contact and a contactor feedback contact exist at all.
5. IMU INT1: the EV_ICM-42688-P header CN1 pin 3 is the source (P-03 item 26); the pulse
   configuration and the interrupt priority are firmware decisions for Phase 2.

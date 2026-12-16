# NUCLEO-H723ZG base controller: Phase 1 pin assignments

**Status: approved by the firmware owner on 16 Dec 2026 and applied** in `OpenAMRobot.ioc`,
`main.c`, `oamr_board_pins.h` and `oamr_board_config.h`. `test_ioc_contract` compares every
table below with the .ioc text and with `main.c` in both directions, so a pin that changes on
one side only fails CI.

## 1. Sources

| Short name | Document | Used for |
|---|---|---|
| DS13313 | STM32H723xE/G datasheet, Rev 5 | Table 7 pin descriptions (I/O structure, "(boot)" marks, ADC channel classes), Table 8 alternate functions, Table 38 LSI, Table 51 I/O static characteristics (RPU, RPD), Tables 80-81 ADC |
| UM2407 | NUCLEO-H723ZG user manual, Rev 6 | Tables 18-21 Zio connectors CN7-CN10, Table 22 morpho CN11/CN12, Table 12 USB pins, Table 14 solder bridges |
| MB1364 | NUCLEO 144 H7 schematic, MB1364-H723ZG-E01, sheet 5 (connectors) | Net names on the Zio connectors (the text layer does not keep the connector-pin association, so pin numbers come from UM2407) |
| RM0468 | STM32H723/733/725/735/730 reference manual, Rev 3 | GPIO reset state (section 11.3.1), SYSCFG_EXTICRx (section 12.4), boot configuration (section 2.6), IWDG (chapter 50) |
| 7.17-K design | The 7.17-K design as stated by the firmware owner (Evans), 16 Dec 2026 | Which signals exist, how the stop buttons, RESET and the sense nodes are wired |

## 2. Existing assignments (unchanged)

All of these are in the .ioc and in the header table. Connector references are UM2407 Rev 6
Tables 18-22; alternate functions are DS13313 Rev 5 Table 8.

| Function | GPIO | Connector pin |
|---|---|---|
| MB7060 front-left UART4 RX / (unused TX) | PB8 / PA0 | CN7-2 (D15) / CN10-29 (D32, SB75) |
| MB7060 front-right UART5 RX / (unused TX) | PD2 / PC12 | CN8-12 (D48) / CN8-10 (D47) |
| MB7060 rear-left UART7 RX / (unused TX) | PF6 / PF7 | CN10-11 (A8, SB54) / CN9-26 (D62) |
| MB7060 rear-right UART8 RX / TX (LD2) | PE0 / PE1 | CN10-33 (D34) / CN11-61 (morpho only) |
| MB7060 triggers FL, FR, RL, RR | PE2, PE3, PG2, PG3 | **CN10-25 (D31)**, CN9-22 (D60), CN8-14 (D49), CN8-16 (D50) |
| TF-Luna front USART2 RX / TX | PD6 / PD5 | CN9-4 (D52) / CN9-6 (D53) |
| TF-Luna rear USART6 RX / TX | PC7 / PC6 | CN7-11 (D21) / CN7-1 (D16) |
| IMU SPI4 SCK, MISO, MOSI, CS | PE12, PE13, PE14, PE11 | CN10-26 (D39), CN10-10 (D3), CN10-8 (D4), CN10-6 (D5) |
| FDCAN1 RX / TX (ZLAC8015D, 500 kbit/s) | PD0 / PD1 | CN9-25 (D67) / CN9-27 (D66) |
| FDCAN2 RX / TX (Daly BMS, 250 kbit/s) | PB12 / PB6 | CN7-7 (D19) / CN10-14 (D1) |
| FDCAN3 RX / TX (lift node, 500 kbit/s) | PD12 / PD13 | CN10-21 (D29) / CN10-19 (D28) |
| USART3 TX / RX (ST-LINK VCP, bench micro-ROS) | PD8 / PD9 | morpho CN12-10 / CN11-69; SB12, SB19 |
| Ethernet RMII (configured, not started) | PA1, PA2, PA7, PC1, PC4, PC5, PB13, PG11, PG13 | on-board LAN8742A |
| Debug | PA13, PA14 (SWD); PB3 (SWO, SB32) | on-board ST-LINK; PB3 is not yet configured as SWO in the .ioc |
| Clocks | PH0 (HSE, ST-LINK MCO), PC14/PC15 (LSE) | on-board |
| LEDs, button | PB0 LD1, PE1 LD2, PB14 LD3, PC13 B1 | on-board |

**Pin-map correction (kept):** the MB7060 front-left trigger on PE2 is on **CN10 pin 25
(D31)**, not CN10 pin 23 (UM2407 Table 21: CN10-23 is D30, PD11). PE2 is also wired to CN9-14
(D56); the two are exclusive through SB67 (UM2407 Table 14 and the note under Table 20).

## 3. Approved pins

| Signal | Dir | GPIO | Zio pin (UM2407) | DS13313 Table 7 / 8 | EXTI | Pull | Reset state |
|---|---|---|---|---|---|---|---|
| `CYCLE_OUT` | out, push-pull, active high | **PG0** | CN9-29 (D65) | FT_h, LQFP144 pin 56; AF only OCTOSPIM_P2_IO4, UART9_RX, FMC_A10 | none | internal pull-down | analog (not driven) until the boot code runs |
| `MAKE_OUT` | out, push-pull, active high | **PG1** | CN9-30 (D64) | TT_h, pin 57; AF OCTOSPIM_P2_IO5, UART9_TX, FMC_A11; additional OPAMP2_VINM (not enabled) | none | internal pull-down | analog until driven low |
| `STOP_CH1_IN` (E-stop button 1) | in | **PD14** | CN7-16 (D10) | FT_h, pin 85; AF TIM4_CH3, UART8_CTS, UART9_RX, FMC_D0 | 14, both edges | internal pull-up | analog until configured |
| `STOP_CH2_IN` (E-stop button 2) | in | **PD15** | CN7-18 (D9) | FT_h, pin 86; AF TIM4_CH4 | 15, both edges | internal pull-up | as above |
| `RESET_DIAG_IN` (RESET) | in | **PF3** | CN7-20 (D8) | FT_ha, pin 13; AF OCTOSPIM_P2_IO3, FMC_A3, TIM23_CH4; additional ADC3_INP5 (not enabled) | 3, both edges | internal pull-up | as above |
| `IMU_INT1_IN` | in | **PG12** | CN10-2 (D7) | FT_h, pin 127; AF includes ETH_MII_TXD1/ETH_RMII_TXD1, which this board does not use (its TXD1 is on PB13) | 12, both edges | internal pull-up | as above |
| `SENSE_A` (battery side of the GX) | ADC1 rank 1 | **PA3** | CN9-1 (A0) | FT_ha, pin 37; **ADC12_INP15**; slow channel | n/a | none | analog (already the right state) |
| `SENSE_M` (between the GX and the AF26) | ADC1 rank 2 | **PC0** | CN9-3 (A1) | FT_ha, pin 26; **ADC123_INP10**; slow channel | n/a | none | analog |

No solder bridge in UM2407 Table 14 affects any of these pins. One EXTI line per pin number:
SYSCFG_EXTICRx selects exactly one port for each line number (RM0468 Rev 3, section 12.4), so
the four inputs use the four different lines 3, 12, 14 and 15. Lines 12, 14 and 15 share the
EXTI15_10 interrupt vector; line 3 has EXTI3. **PB1 (A3, ADC12_INP5, CN9-7) stays a spare
analog input: not configured and not named.** There is no B sense: the 7.17-K soft start
compares A with M.

### 3.1 CYCLE and MAKE

Plain GPIO push-pull outputs, active high (high = the module is commanded on), low at reset
and at every watchdog trip. They drive a DIN-rail module with a 3.3 V logic input.
**TODO(Evans): the module, its input current and the drive requirement are not chosen; no part
is named and no current is assumed.**

- Boot sequence (`board_boot_safe_outputs`, before `HAL_Init`): the pin becomes an input with the internal
  pull-down (DS13313 Table 51: RPD 30 to 50 kohm), the data register is written low, then the
  driver is enabled. The pull-down stays on afterwards (harmless on a push-pull output; it is
  also what the generated GPIO init configures).
- **Hardware, recorded (value TODO(Evans)):** an external pull-down is fitted on each of the two
  signals on the board. Until the boot code runs, and again during every watchdog reset, the
  pins are analog and undriven (RM0468 section 11.3.1: GPIOx_MODER resets to analog for
  ports other than A and B, "most of the I/O ports are configured in analog mode"). The
  external pull-down is what keeps the load off in that interval.
- **Not boot-strap, option-byte or debug pins.**
  - BOOT0 is a dedicated pin, on CN11 pin 7 (UM2407 Table 22, note 1: default 0, set to 1 by
    a jumper on CN11 5-7). The boot address comes from the BOOT_ADD0/BOOT_ADD1 option bytes
    (RM0468 section 2.6, Table 9). No GPIO is a boot-strap input on this device.
  - DS13313 Table 7 gives a "(boot)" mark to the pins the system bootloader uses (for
    example PA3, PA9-PA12, PD8/PD9); PG0 and PG1 carry none.
  - The debug pins are PA13 (SWDIO), PA14 (SWCLK), PA15 (JTDI), PB3 (SWO/JTDO) and PB4 (NJTRST)
    (RM0468 section 11.3.1, which also gives their reset pulls). PG0 and PG1 are none of them,
    and neither is any other new pin; `OAMR_BOARD_RESERVED_PIN_TABLE` lists them and the
    contract test keeps every non-debug signal off them.

### 3.2 E-stop buttons and RESET

The two E-stop buttons (`STOP_CH1_IN`, `STOP_CH2_IN`) and RESET (`RESET_DIAG_IN`) are read through
spare dry contact blocks wired straight to GPIO with pull-ups to 3.3 V. There is no isolation.
A closed contact pulls the pin low (**input low = contact closed**).

- **Hardware, recorded (values TODO(Evans)):** external pull-ups of 4.7 to 10 kohm to 3.3 V
  and a small RC on each input. The internal pull-up (DS13313 Table 51: RPU 30 to 50 kohm) is
  enabled as well; it is optional and must not be the only pull-up.
- **Contact sense (NO or NC) is a named parameter, TODO(Evans):** `OAMR_STOP_CH1_CONTACT_SENSE`,
  `OAMR_STOP_CH2_CONTACT_SENSE`, `OAMR_RESET_CONTACT_SENSE`. It is `UNSET` until decided, and an
  unset sense fails to the safe side: an E-stop reads as pressed and RESET as not pressed
  (`oamr_estop_pressed`, `oamr_reset_pressed`). For the E-stops an NC block is the safe choice,
  because a broken wire then reads as pressed.
- **Open question:** whether the extra contact blocks fit on the buttons is still being
  checked, which is why the sense is a parameter and not a constant.
- Software debounce (`oamr_debounce`): a level is accepted after it has been the same on every
  sample for the stable time: 10 ms for the stops, 30 ms for RESET (`OAMR_STOP_INPUT_STABLE_US`,
  `OAMR_RESET_INPUT_STABLE_US`). No datasheet value was used. A pushbutton contact block settles in
  a few milliseconds, and a longer time delays a stop indication; the default is a starting
  point, TODO(Evans): check the bounce of the fitted blocks with a scope. The state is UNKNOWN
  until the input has been stable once, and returns to UNKNOWN after a sampling gap longer
  than 50 ms.
- EXTI on both edges only counts edges (diagnostics, and a way to see a pulse shorter than the
  loop period); the level that matters is the debounced one read in the main loop.

### 3.3 IMU INT1

PG12 with the internal pull-up and both edges. Its polarity and drive depend on how the IMU's
INT1 is configured in Phase 2; a pull-up with both edges works with an open-drain active-low
line and with a push-pull line of either polarity. TODO(Evans): fix pull and edge in Phase 2.

### 3.4 A and M (47 kohm / 3.9 kohm dividers)

| Quantity | Value |
|---|---|
| Ratio | 3.9 / 50.9 = 0.076621 |
| **32 V at the input** | 32 x 3.9 / 50.9 = **2.452 V** at the ADC pin (code 48692 of 65535 at 16 bit), so 32 V gives 2.45 V |
| Full-scale input at 3.3 V reference | 3.3 x 50.9 / 3.9 = 43.069 V |
| At 27.6 V (charger CV) / 20.0 V / 29.2 V | 2.115 V / 1.532 V / 2.237 V |
| 1 V (all-open threshold) | 77 mV at the pin, code 1522 |
| Source resistance seen by the ADC | 47 k in parallel with 3.9 k = 3.60 kohm |

- **Sampling scheme.** One ADC1 regular sequence converts A (rank 1, PA3, ADC1_INP15) and
  then M (rank 2, PC0, ADC1_INP10), back to back, started by software, 16 bit, ADC clock
  24 MHz (AHB clock / 4), sampling time 810.5 cycles (the longest, because the source is 3.6 kohm
  and the filter capacitor is not known yet; DS13313 Table 80). One conversion is
  810.5 + 0.5 + 8 = 819 cycles = 34.1 us, so A and M of one sequence are 34 us apart. The
  sequence repeats N = 16 times, so one reading takes 32 conversions = 1.09 ms, and the two
  averages come from the same window and not from two loop passes. One reading is taken every
  20 ms.
- **N (`OAMR_SENSE_AVG_SAMPLES`) = 16** is a power of two that cuts uncorrelated converter noise
  by 4 (2 bits) and costs 1.09 ms of the 45 ms loop budget. One code is 0.66 mV at the input,
  so averaging matters at the 1 V and few-volt thresholds, not in the 20 to 29 V range.
  TODO(Evans): tune on the bench. `oamr_adc_average` is a portable pure function (average with
  rounding, min, max, saturation count, scaling through the divider) with host tests for
  averaging, scaling, saturation at full scale and a reading near 0 V.
- **Contactor state is inferred in a later phase** from A and M alone (no feedback contact
  exists): M close to A means the GX is closed; M below 1 V means everything is open. Named
  parameters: `OAMR_SENSE_M_ALL_OPEN_MAX_MV` = 1000 and `OAMR_SENSE_M_CLOSE_TO_A_DIFF_MV` = 0,
  **TODO(Evans): the allowed |A - M| is not decided; 0 means "not decided"**, and the later
  phase must not report "closed" while it is 0.
- **Hardware, recorded (values and parts TODO(Evans)):** each input has a small RC filter and a
  clamp to 3.3 V. None is assumed here. Note for that design: DS13313 Table 80 gives a maximum
  external input impedance of 170 ohm for 16-bit conversions (tolerance 10 LSB) and a 4 pF
  internal sample capacitor, and the divider alone is 3.6 kohm, so the filter capacitor has to
  supply the sampling charge. The charge-sharing bound 2^16 x 4 pF = 262 pF is only the
  minimum for 1 LSB; this is arithmetic from the table values, not a design value.
- On this package the pins UM2407 calls A2 (PC3) and A4 (PC2) are the analog-only pins
  PC3_C and PC2_C (DS13313 Table 7, LQFP144 pins 29 and 28), so they are not used. A0 (PA3)
  and A1 (PC0) have no solder bridge. PA3 is the system bootloader's USART2_RX pin ("(boot)"):
  that matters only in system-memory boot (BOOT0 high), never at a normal Flash boot.

## 4. USB pins and the transport

The ST-LINK USB is bench-only (7.17-K design). On the bench, micro-ROS may run on USART3
through the ST-LINK VCP. On the robot it is planned over the H723's own USB OTG port (CDC
class); Ethernet only once its hard fault is fixed. Phase 1 implements neither micro-ROS nor
USB. What it does:

- `OAMR_MICROROS_TRANSPORT` in `oamr_board_config.h` is the single selection point (USART3_VCP,
  USB_CDC or ETHERNET; bench default USART3_VCP). The transport sits behind one adapter, so
  the switch touches this value and that adapter, never the core.
- **Reserved and free, checked by the contract test:** PA11 (OTG_FS DM) and PA12 (DP), and the
  other USB pins of UM2407 Table 12: PA9 (VBUS sense), PA10 (ID), PD10 (power-switch enable)
  and PG7 (over-current alarm). No new pin uses any of them. PA3 has OTG_HS_ULPI_D0 as AF10
  (DS13313 Table 8); the board has no ULPI PHY and uses the full-speed port, so that does not
  conflict.

## 5. TZBOT charger fault input

Not in the pin table. The name `CHARGER_FAULT_IN` stays a documented TBD with no GPIO
reserved. Finding: the 7.17-K design (Evans, 16 Dec) does not fit the wireless charging set,
its receiver or the start and fault lines to the STM32; charging is through a wired inlet and
an off-board charger. The input belongs to the charging path and would only return with a
wireless receiver. **Recommendation: remove.** TODO(Evans): confirm.

## 6. Rejected candidates

| Pin | Reason |
|---|---|
| PA0, PB0, PB14, PC13, PE1 | LED, user button, UART4_TX runtime exception (SB75, SB58, SB51) |
| PA13, PA14, PA15, PB3, PB4 | SWD, JTAG, SWO (SB32) |
| PD8, PD9 | USART3 on the ST-LINK VCP (SB12, SB19) |
| PA1, PA2, PA7, PC1, PC4, PC5, PB13, PG11, PG13 | Ethernet RMII (SB57, SB64, SB72, SB36, SB29, JP6, SB27, SB30, SB31) |
| PA9-PA12, PG7, PD10 | USB OTG FS, reserved |
| PE4, PE5, PG14 | Trace pins; kept free so parallel trace stays possible |
| PE6 (SB71/SB73), PE9 (SB28/SB70), PE2, PB2/PG6 (QSPI, SB63/SB59) | solder-bridge selected or already used |
| PF0, PF1 | main-clock solder bridges SB44/SB46 and encoder candidates |
| PD3, PD4, PD7 | USART2 CTS/RTS/CK on the same connector as the TF-Luna UART; left free |
| PC2/PC3, PF10/PB8/PB9, PF4/PF5/PF6 | see 3.4: analog-only pins, solder-bridged I2C/ADC pins, UART7 |
| PC8-PC11 | SDMMC nets on CN8; usable, left as spares |
| PB1 | spare analog input, not configured |

## 7. Open items for the owner

1. TODO(Evans) hardware values: external pull-down on CYCLE and MAKE; pull-ups (4.7 to 10 kohm)
   and RC on the three contact inputs; RC filter and 3.3 V clamp on A and M.
2. TODO(Evans): the DIN-rail module for CYCLE/MAKE (input current, drive requirement).
3. TODO(Evans): contact sense (NO/NC) of the two stop blocks and the RESET block; whether the
   spare blocks fit the buttons at all.
4. TODO(Evans): the allowed |A - M| for "M close to A".
5. TODO(Evans): the ADC filter capacitor, once chosen, against DS13313 Table 80 (sampling time
   and N).
6. TODO(Evans): bounce time of the fitted contact blocks (debounce times).
7. TZBOT: confirm the removal (section 5).

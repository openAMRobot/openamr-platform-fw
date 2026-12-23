# NUCLEO-H723ZG base controller: pin assignments (Phase 2, Architecture E)

**Supersedes `phase1-pins.md`** (removed in the same commit). Status: the assignments below are in
`OpenAMRobot.ioc`, `main.c`, `oamr_board_pins.h` and `oamr_board_config.h`.
`test_ioc_contract` compares every table below with the .ioc text and with `main.c` in both
directions, so a pin that changes on one side only fails CI. Two items were approved by the owner and are applied
(the Y32 input on PC8 and the robot micro-ROS UART9 on PD14 and PD15): the decision record is
[y32-and-robot-uart-proposal](y32-and-robot-uart-proposal.md).

**Architecture E (7.17-K).** The stop circuit is a safety relay (Pilz PNOZ s3) and two contactors (ABB AF26) in
series, one pole per zone, fully hardwired, direct switch-on (no soft start). The firmware neither drives nor
reads the stop circuit's contacts. The earlier pins for it are gone (section 3).

## 1. Sources

| Short name | Document | Used for |
|---|---|---|
| DS13313 | STM32H723xE/G datasheet, Rev 5 | Table 7 pin descriptions (I/O structure, "(boot)" marks, ADC channel classes), Table 8 alternate functions, Table 38 LSI, Table 51 I/O static characteristics (RPU, RPD), Tables 80-81 ADC |
| UM2407 | NUCLEO-H723ZG user manual, Rev 6 | Tables 18-21 Zio connectors CN7-CN10, Table 22 morpho CN11/CN12, Table 12 USB pins, Table 14 solder bridges |
| MB1364 | NUCLEO 144 H7 schematic, MB1364-H723ZG-E01, sheet 5 (connectors) | Net names on the Zio connectors (the text layer does not keep the connector-pin association, so pin numbers come from UM2407) |
| RM0468 | STM32H723/733/725/735/730 reference manual, Rev 3 | GPIO reset state (section 11.3.1), SYSCFG_EXTICRx (section 12.4), boot configuration (section 2.6), IWDG (chapter 50) |
| Architecture E (7.17-K) | The design as stated by the firmware owner (Evans), 16 Dec 2026 | Which signals exist |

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

The sensor UARTs (UART4, UART5, UART7, UART8, USART2, USART6) are initialised and have **no receive path yet**:
step 2.1 removed the DMA that was set up for USART2 and USART6 (docs/bringup/h723-cubemx-checklist.md,
"No DMA").

**Pin-map correction (kept):** the MB7060 front-left trigger on PE2 is on **CN10 pin 25
(D31)**, not CN10 pin 23 (UM2407 Table 21: CN10-23 is D30, PD11). PE2 is also wired to CN9-14
(D56); the two are exclusive through SB67 (UM2407 Table 14 and the note under Table 20).

## 3. Changes for Architecture E

| Pin | Before (Phase 1) | Now |
|---|---|---|
| **PD14** | STOP_CH1_IN (E-stop 1, EXTI14) | **removed** as an input; now **UART9_RX** of the robot micro-ROS UART (section 4) |
| **PD15** | STOP_CH2_IN (E-stop 2, EXTI15) | **removed** as an input; now **UART9_TX** (section 4) |
| **PF3** | RESET_DIAG_IN (RESET, EXTI3) | **removed**: same; `EXTI3_IRQn` and its handler removed |
| **PC0** | SENSE_M, ADC1_INP10 (rank 2) | **removed**: same; ADC1 converts one channel |
| PG0 | CYCLE_OUT | **RESERVED_OUT_PG0**: reserved push-pull output, held low from reset (section 5) |
| PG1 | MAKE_OUT | **RESERVED_OUT_PG1**: same |
| PA3 | SENSE_A, ADC1_INP15 (rank 1) | **kept**: the battery voltage A, diagnostics and a backup for FW-6 (section 6) |
| PG12 | IMU_INT1_IN, EXTI12 | **kept** (section 4) |
| PB1 | spare analog input | **spare analog input**, not configured |
| (new) PC8 | | **Y32_IN**, the PNOZ s3 Y32 input (section 4; y32-and-robot-uart-proposal.md) |
| (new) PD14, PD15 | | **UART9_RX / UART9_TX**, the robot micro-ROS UART (section 4) |

Removed with the pins: the E-stop and RESET dry-contact helpers (`firmware/safety_io/dry_contact` and its host
test), the contact-sense and stable-time parameters in `oamr_board_config.h`, the M thresholds, the
A minus M value, the precharge timeout and the "no automatic retry" parameter, and the board code that read the
three contact inputs. The portable debouncer (`firmware/safety_io/debounce`) stays, with its "unknown" start, and is used for Y32.

## 4. Approved pins in use

| Signal | Dir | GPIO | Zio pin (UM2407) | DS13313 Table 7 / 8 | EXTI | Pull | Reset state |
|---|---|---|---|---|---|---|---|
| `RESERVED_OUT_PG0` | out, push-pull | **PG0** | CN9-29 (D65) | FT_h, LQFP144 pin 56; AF only OCTOSPIM_P2_IO4, UART9_RX, FMC_A10 | none | internal pull-down | analog (not driven) until the boot code runs |
| `RESERVED_OUT_PG1` | out, push-pull | **PG1** | CN9-30 (D64) | TT_h, pin 57; AF OCTOSPIM_P2_IO5, UART9_TX, FMC_A11; additional OPAMP2_VINM (not enabled) | none | internal pull-down | analog until driven low |
| `IMU_INT1_IN` | in | **PG12** | CN10-2 (D7) | FT_h, pin 127; AF includes ETH_MII_TXD1/ETH_RMII_TXD1, which this board does not use (its TXD1 is on PB13) | 12, both edges | internal pull-up | analog until configured |
| `Y32_IN` (PNOZ s3 Y32, through an optocoupler SFH617A-3: PC8 low = Y32 high = contacts closed) | in | **PC8** | CN8-2 (D43) | FT_h; AF include TRACED1, TIM3_CH3, TIM8_CH3, USART6_CK, UART5_RTS, SDMMC1_D0 (none used) | 8, both edges (counted); level read and debounced in the main loop | internal pull-up (backup of the external 10 kohm) | analog until configured |
| `UART9_RX` (robot micro-ROS UART) | in | **PD14** | CN7-16 (D10) | FT_h; **AF11 UART9_RX** | none | none | analog until configured |
| `UART9_TX` (robot micro-ROS UART) | out | **PD15** | CN7-18 (D9) | FT_h; **AF11 UART9_TX** | none | none | analog until configured |
| `SENSE_A` (battery voltage) | ADC1 rank 1 | **PA3** | CN9-1 (A0) | FT_ha, pin 37; **ADC12_INP15**; slow channel | n/a | none | analog (already the right state) |

No solder bridge in UM2407 Table 14 affects any of these pins. One EXTI line per pin number
(SYSCFG_EXTICRx selects exactly one port for each line, RM0468 Rev 3, section 12.4): lines 12 (PG12, vector
EXTI15_10) and 8 (PC8, vector EXTI9_5) are in use. **PB1 (A3, ADC12_INP5, CN9-7) stays a spare analog input: not configured and not named.**

## 5. Reserved outputs PG0 and PG1

Plain GPIO push-pull outputs, low at reset and at every watchdog trip, never driven high by any code. They are the
reserved pins of the earlier contactor design (renamed: Architecture E has no firmware-driven contactor control),
kept so that a wire or a part that is still connected to them sees a low level.

- Boot sequence (`board_boot_safe_outputs`, before `HAL_Init`): the pin becomes an input with the internal
  pull-down (DS13313 Table 51: RPD 30 to 50 kohm), the data register is written low, then the
  driver is enabled. The pull-down stays on afterwards (harmless on a push-pull output; it is
  also what the generated GPIO init configures). A Renode boot test checks, from the first instruction and across
  a watchdog reset, that neither pin ever rises.
- **Hardware, recorded (value TODO(Evans)):** an external pull-down, if fitted. Until the boot code runs, and again
  during every watchdog reset, the pins are analog and undriven (RM0468 section 11.3.1: GPIOx_MODER resets to analog
  for ports other than A and B).
- **Not boot-strap, option-byte or debug pins.**
  - BOOT0 is a dedicated pin, on CN11 pin 7 (UM2407 Table 22, note 1). The boot address comes from the
    BOOT_ADD0/BOOT_ADD1 option bytes (RM0468 section 2.6, Table 9). No GPIO is a boot-strap input on this device.
  - DS13313 Table 7 gives a "(boot)" mark to the pins the system bootloader uses (for example PA3, PA9-PA12,
    PD8/PD9); PG0 and PG1 carry none.
  - The debug pins are PA13 (SWDIO), PA14 (SWCLK), PA15 (JTDI), PB3 (SWO/JTDO) and PB4 (NJTRST)
    (RM0468 section 11.3.1). `OAMR_BOARD_RESERVED_PIN_TABLE` lists them and the contract test keeps every
    non-debug signal off them.

## 6. IMU INT1, and the A sense

### IMU INT1

PG12 with the internal pull-up and both edges. Its polarity and drive depend on how the IMU's
INT1 is configured in Phase 2; a pull-up with both edges works with an open-drain active-low
line and with a push-pull line of either polarity. EXTI only counts edges. TODO(Evans): fix pull and edge in Phase 2.

### A: the battery voltage on PA3 (47 kohm / 3.9 kohm divider)

Read for diagnostics and as a backup for FW-6; **not a safety input**, nothing in the stop path depends on it.

| Quantity | Value |
|---|---|
| Ratio | 3.9 / 50.9 = 0.076621 |
| **32 V at the input** | 32 x 3.9 / 50.9 = **2.452 V** at the ADC pin (12-bit code 3043 of 4095) |
| Full-scale input at 3.3 V reference | 3.3 x 50.9 / 3.9 = 43.069 V (code 4095) |
| One 12-bit code | 0.81 mV at the pin, 10.5 mV at the input |
| At 27.6 V (charger CV) / 20.0 V / 29.2 V | 2.115 V / 1.533 V / 2.237 V |
| Source resistance seen by the ADC | 47 k in parallel with 3.9 k = 3.60 kohm |

- **ADC front end, hardware (the values are the owner's decision):** 0.1 % resistors in the divider; 100 nF X7R from
  the ADC pin to ground, close to the pin; a low-leakage diode clamp pair (for example BAV199) from the pin to 3.3 V
  and to ground (not Schottky diodes: a warm Schottky's leakage shifts a reading by tenths of a volt through the divider).
- **Why the 100 nF:** the divider looks like 3.6 kohm, so the pin has a time constant of 3.6 kohm x 100 nF = 0.36 ms
  (about 440 Hz), and the capacitor supplies the sampling charge. The converter's 4 pF sample capacitor
  (DS13313 Table 80) is 4e-5 of the 100 nF, so one sample moves the pin by at most 2.4 V x 4e-5 = 0.1 mV, 0.12 of a
  code.
- **Sampling scheme.** ADC1, 12 bits, one regular conversion of one channel (rank 1, PA3, ADC1_INP15), **started by
  software and polled for the end of the conversion**: no scan, no continuous mode, no DMA, no interrupt. ADC clock
  24 MHz (AHB clock / 4), the longest sampling time (810.5 cycles); one conversion is
  810.5 + 0.5 + 6 = 817 cycles = 34.0 us (DS13313 Table 80). The conversion is repeated **N = 16** times and the samples
  are averaged in firmware (`oamr_adc_average`: average with rounding, min, max, saturation count, scaling through the
  divider), so one reading takes 16 conversions = 0.54 ms; one reading is taken every 20 ms and is stale after 60 ms.
  `test_image_rules` checks these properties in the .ioc and the sources.
  The requirement of the earlier design that two channels be sampled close together is gone with the second channel.
- **N (`OAMR_SENSE_AVG_SAMPLES`) = 16** cuts uncorrelated converter noise by 4 (2 bits) and costs 0.54 ms of the
  45 ms loop budget. TODO(Evans): tune on the bench.
- On this package the pins UM2407 calls A2 (PC3) and A4 (PC2) are the analog-only pins
  PC3_C and PC2_C (DS13313 Table 7, LQFP144 pins 29 and 28), so they are not used. PA3 is the system bootloader's
  USART2_RX pin ("(boot)"): that matters only in system-memory boot (BOOT0 high), never at a normal Flash boot.

## 7. The micro-ROS UART (no USB)

micro-ROS talks to the host over a UART on the bench and on the robot; USB CDC is not part of the plan and Ethernet
only once its hard fault is fixed. The ST-LINK USB is bench-only.

- `OAMR_MICROROS_UART` in `oamr_board_config.h` is the single selection point: `BENCH` (the default) is USART3 on PD8/PD9
  through the ST-LINK VCP (115200 8N1); `ROBOT` is **UART9 on PD14 (RX) and PD15 (TX), AF11**, 115200 8N1, wired to the UART GH 1.25 header
  J8 of the Seeed reComputer Robotics J4011 (`/dev/ttyTHS1`), crossed (H723 TX to the Jetson RX) with a common ground
  (y32-and-robot-uart-proposal.md). The robot image is built with `cmake --preset Release-Robot`
  (`OAMR_MICROROS_UART=ROBOT`). Both UARTs are initialised in every build; only the selected one has the receive path. The byte path sits behind one adapter (`oamr_byte_transport_t`, read, write,
  available, dropped, errors), so the switch touches this value and `board_transport.c`, never the core.
- Receive: the RXNE (RXFNE) interrupt, with the error interrupt, into a 1024-byte ring buffer; overrun, framing, noise
  and parity flags are counted and cleared; a byte with a framing, noise or parity flag is dropped. No DMA, no IDLE flag.
  The sensor UARTs (UART4, UART5, UART7, UART8, USART2, USART6) have **no receive path**.
- **Reserved, checked by the contract test:** PA9, PA10 (VBUS sense, ID), PA11 (OTG_FS DM), PA12 (DP), PD10 (power-switch
  enable) and PG7 (over-current alarm) are not used by any signal and no USB peripheral is enabled. With USB dropped they
  may become usable; the decision record (y32-and-robot-uart-proposal.md) says what the Nucleo connects to each before any of them is used. PA3 has OTG_HS_ULPI_D0
  as AF10 (DS13313 Table 8); the board has no ULPI PHY, so that does not conflict.

## 8. Rejected candidates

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
| PC2/PC3, PF10/PB8/PB9, PF4/PF5/PF6 | analog-only pins, solder-bridged I2C/ADC pins, UART7 |
| PC9-PC11 | SDMMC nets on CN8; usable, left as spares (PC8 is Y32_IN) |
| PB1 | spare analog input, not configured |

## 9. Open items for the owner

1. TODO(Evans): the external pull-down value on PG0 and PG1, if one is fitted.
2. TODO(Evans): the Y32 debounce time, the Y32 high voltage under load, the `VDD_UART` level of the Jetson header and flow control (open items of y32-and-robot-uart-proposal.md).
3. TODO(Evans): N for the A averaging, and the IMU INT1 pull and edge in Phase 2.

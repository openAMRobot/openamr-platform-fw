/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BOARD_PINS_H
#define OAMR_BOARD_PINS_H

/*
 * Pin assignments of the NUCLEO-H723ZG base controller, as data.
 *
 * OAMR_BOARD_IOC_PIN_TABLE lists every pin that OpenAMRobot.ioc assigns a
 * signal to, with the signal name CubeMX stores. A host test compares this
 * table with the .ioc text in both directions, so a pin changed in CubeMX
 * and not here (or the reverse) fails CI.
 *
 * OAMR_BOARD_OUTPUT_TABLE lists every discrete output the firmware drives,
 * the level at which it is inactive and whether it has an internal pull-down.
 * The boot code applies it before any peripheral starts. Pins are not driven
 * at all between reset and that point (STM32H7 GPIO reset state; RM0468
 * section 11.3.1), which external hardware has to cover.
 *
 * OAMR_BOARD_INPUT_TABLE lists the discrete inputs with their internal pull
 * and EXTI edge. OAMR_BOARD_ADC_TABLE lists the ADC1 sense input (A, the battery voltage).
 *
 * Architecture E (7.17-K) removed the E-stop and RESET contact inputs (PD14, PD15, PF3) and the M divider input
 * (PC0): PD14 and PD15 are now UART9; PF3 and PC0 are not configured and stay in their reset (analog) state. PG0 and PG1 are reserved outputs.
 * Approved by the owner and assigned: the PNOZ s3 Y32 input on PC8 (CN8-2) and the robot micro-ROS UART9 on
 * PD14 (RX) and PD15 (TX), which are free since Architecture E removed the E-stop inputs
 * (docs/hardware/stm32h723/y32-and-robot-uart-proposal.md).
 *
 * OAMR_BOARD_RESERVED_PIN_TABLE lists pins that no signal may use: the debug
 * pins and the USB pins. The host test checks that none of them is in the
 * .ioc.
 *
 * Connector and pin references: UM2407 Rev 6 Tables 18-21 (Zio CN7-CN10) and
 * Table 22 (morpho); alternate functions: DS13313 Rev 5 Table 8; pin numbers:
 * DS13313 Rev 5 Table 7 (LQFP144).
 */

/* X(port, pin, ioc_signal) */
#define OAMR_BOARD_IOC_PIN_TABLE(X) \
    X('A', 0, "UART4_TX") \
    X('A', 1, "ETH_REF_CLK") \
    X('A', 2, "ETH_MDIO") \
    X('A', 3, "ADC1_INP15") \
    X('A', 7, "ETH_CRS_DV") \
    X('A', 13, "DEBUG_JTMS-SWDIO") \
    X('A', 14, "DEBUG_JTCK-SWCLK") \
    X('B', 6, "FDCAN2_TX") \
    X('B', 8, "UART4_RX") \
    X('B', 12, "FDCAN2_RX") \
    X('B', 13, "ETH_TXD1") \
    X('C', 1, "ETH_MDC") \
    X('C', 4, "ETH_RXD0") \
    X('C', 5, "ETH_RXD1") \
    X('C', 6, "USART6_TX") \
    X('C', 7, "USART6_RX") \
    X('C', 8, "GPXTI8") \
    X('C', 12, "UART5_TX") \
    X('C', 14, "RCC_OSC32_IN") \
    X('C', 15, "RCC_OSC32_OUT") \
    X('D', 0, "FDCAN1_RX") \
    X('D', 1, "FDCAN1_TX") \
    X('D', 2, "UART5_RX") \
    X('D', 5, "USART2_TX") \
    X('D', 6, "USART2_RX") \
    X('D', 8, "USART3_TX") \
    X('D', 9, "USART3_RX") \
    X('D', 12, "FDCAN3_RX") \
    X('D', 13, "FDCAN3_TX") \
    X('D', 14, "UART9_RX") \
    X('D', 15, "UART9_TX") \
    X('E', 0, "UART8_RX") \
    X('E', 1, "UART8_TX") \
    X('E', 2, "GPIO_Output") \
    X('E', 3, "GPIO_Output") \
    X('E', 11, "GPIO_Output") \
    X('E', 12, "SPI4_SCK") \
    X('E', 13, "SPI4_MISO") \
    X('E', 14, "SPI4_MOSI") \
    X('F', 6, "UART7_RX") \
    X('F', 7, "UART7_TX") \
    X('G', 0, "GPIO_Output") \
    X('G', 1, "GPIO_Output") \
    X('G', 2, "GPIO_Output") \
    X('G', 3, "GPIO_Output") \
    X('G', 11, "ETH_TX_EN") \
    X('G', 12, "GPXTI12") \
    X('G', 13, "ETH_TXD0") \
    X('H', 0, "RCC_OSC_IN")

/*
 * X(name, port, pin, inactive_level, pull_down, ioc_signal)
 *
 * MB7060 triggers: low between readings, pulse high at least 20 us to range.
 * IMU chip select is active low. LD2 (PE1, yellow LED) is on when the pin is
 * high (UM2407 section 7.6.1); PE1 is UART8_TX in the .ioc and is released to
 * a GPIO output at start-up by the runtime exception in main.c.
 *
 * RESERVED_OUT_PG0 (PG0, CN9-29 D65) and RESERVED_OUT_PG1 (PG1, CN9-30 D64): push-pull,
 * low at reset and at every watchdog trip. They are reserved (Architecture E, 7.17-K, has no
 * firmware-driven contactor control) and nothing drives them high. The internal pull-down is on
 * while the pin is still an input and stays on. An external pull-down is TODO(Evans) (none is
 * connected now). Neither pin is a boot-strap, option-byte or debug pin: BOOT0 is a dedicated pin on
 * CN11-7 (UM2407 Table 22) and the boot address comes from option bytes
 * (RM0468 section 2.6); the debug pins are PA13, PA14, PA15, PB3 and PB4
 * (RM0468 section 11.3.1, listed in OAMR_BOARD_RESERVED_PIN_TABLE). DS13313
 * Table 7: PG0 is FT_h (LQFP144 pin 56), PG1 is TT_h (pin 57); their only
 * alternate functions are OCTOSPIM_P2_IO4/5, UART9_RX/TX and FMC_A10/A11, and
 * neither carries a "(boot)" bootloader mark in Table 7.
 */
#define OAMR_BOARD_OUTPUT_TABLE(X) \
    X("MB7060_TRIG_FRONT_LEFT", 'E', 2, 0, 0, "GPIO_Output") \
    X("MB7060_TRIG_FRONT_RIGHT", 'E', 3, 0, 0, "GPIO_Output") \
    X("MB7060_TRIG_REAR_LEFT", 'G', 2, 0, 0, "GPIO_Output") \
    X("MB7060_TRIG_REAR_RIGHT", 'G', 3, 0, 0, "GPIO_Output") \
    X("IMU_CS_N", 'E', 11, 1, 0, "GPIO_Output") \
    X("LD2_DEBUG_LED", 'E', 1, 0, 0, "UART8_TX") \
    X("RESERVED_OUT_PG0", 'G', 0, 0, 1, "GPIO_Output") \
    X("RESERVED_OUT_PG1", 'G', 1, 0, 1, "GPIO_Output")

/* Internal pull selection and EXTI edge of an input. */
#define OAMR_PIN_PULL_NONE 0
#define OAMR_PIN_PULL_UP 1
#define OAMR_PIN_PULL_DOWN 2
#define OAMR_EXTI_NONE 0
#define OAMR_EXTI_RISING_FALLING 3

/*
 * X(name, port, pin, pull, exti, ioc_signal)
 *
 * IMU_INT1_IN (PG12, CN10-2 D7, EXTI12): FT_h (pin 127). Its polarity and
 * drive depend on how the IMU's INT1 is configured in Phase 2, so the pin has
 * the internal pull-up and both edges. TODO(Evans): fix pull and edge then.
 *
 * Y32_IN (PC8, CN8-2 D43, EXTI8): the PNOZ s3 semiconductor output Y32 through an OPTOCOUPLER (owner's decision, 17 Dec):
 * Vishay SFH617A-3 (document 83740; CTR bin 100 to 200 % at IF = 10 mA, at least 34 % at IF = 1 mA); Y32 -> 4.7 kohm -> LED
 * anode, 10 kohm across the LED (keeps the LED off at the 0.1 mA residual current of Y32), LED cathode -> PNOZ 0 V; the
 * opto transistor pulls PC8 to ground; an external 10 kohm pull-up to 3V3.
 * The input is therefore INVERTED: PC8 low = Y32 high = safety contacts CLOSED; PC8 high = contacts open, or Y32 off, or
 * a broken wire, or the opto open. The internal pull-up of the pin is on as a backup of the external 10 kohm, so that a
 * missing pull-up still reads "open" (= stop). Both edges are counted by EXTI; the level is read and debounced in the main
 * loop. The polarity is a build constant, OAMR_Y32_CONTACTS_CLOSED_LEVEL (default 0, the opto); the pull follows it
 * (closed level 0: pull-up; closed level 1: pull-down, for a front end that is high when closed), and the .ioc has to be
 * regenerated for a change (test_ioc_contract compares it with the constant). Y32 is diagnostic only: the stop is hardwired.
 * Fault cases that read "open" (stop): opto open, wire break, Y32 off, the pull-up missing. Cases that read "closed" and
 * that this input cannot detect: PC8 shorted to ground, a shorted opto transistor; acceptable because Y32 is diagnostic only.
 * The arithmetic is in docs/hardware/stm32h723/y32-and-robot-uart-proposal.md.
 *
 * One EXTI line per pin number (SYSCFG_EXTICRx selects one port per line,
 * RM0468 section 12.4): lines 12 and 8 are used, once each.
 */
/* Level of PC8 when the Y32 safety contacts are closed: 0 for the optocoupler front end (default), 1 for a front end
 * that is high when closed. The pull that makes an unconnected pin read "open" follows from it. */
#ifndef OAMR_Y32_CONTACTS_CLOSED_LEVEL
#define OAMR_Y32_CONTACTS_CLOSED_LEVEL 0
#endif
#if OAMR_Y32_CONTACTS_CLOSED_LEVEL == 0
#define OAMR_Y32_PULL OAMR_PIN_PULL_UP
#elif OAMR_Y32_CONTACTS_CLOSED_LEVEL == 1
#define OAMR_Y32_PULL OAMR_PIN_PULL_DOWN
#else
#error "OAMR_Y32_CONTACTS_CLOSED_LEVEL must be 0 or 1"
#endif

#define OAMR_BOARD_INPUT_TABLE(X) \
    X("IMU_INT1_IN", 'G', 12, OAMR_PIN_PULL_UP, OAMR_EXTI_RISING_FALLING, "GPXTI12") \
    X("Y32_IN", 'C', 8, OAMR_Y32_PULL, OAMR_EXTI_RISING_FALLING, "GPXTI8")

/*
 * X(name, port, pin, rank, adc_channel, ioc_signal)
 *
 * A, the battery voltage, is PA3 = ADC12_INP15 (CN9-1, A0) (UM2407 Table 20), a "slow" ADC
 * channel (DS13313 Table 81 note 5), read for diagnostics and as a backup for FW-6: one
 * software-started conversion of one channel, averaged in firmware. The M input (PC0, ADC1_INP10)
 * of the earlier design was removed with Architecture E and is not configured. PB1 (A3,
 * ADC12_INP5, CN9-7) is kept as a spare analog input: not configured, no signal name. On this
 * package A2/A4 are PC3_C/PC2_C (analog-only pins) and are not used.
 * PA3 is the system bootloader's USART2_RX pin ("(boot)", DS13313 Table 7);
 * that only matters in system-memory boot (BOOT0 high), never at a normal
 * Flash boot.
 */
#define OAMR_BOARD_ADC_TABLE(X) \
    X("SENSE_A", 'A', 3, 1, 15, "ADC1_INP15")

/*
 * X(port, pin, why). No signal may be assigned to these pins.
 *
 * SWD/JTAG: PA13 SWDIO, PA14 SWCLK, PA15 JTDI, PB3 SWO/JTDO (SB32), PB4 NJTRST
 * (RM0468 section 11.3.1; UM2407 Table 14 for SB32).
 *
 * USB: not used (micro-ROS runs over a UART, bench and robot; the robot UART is UART9 on PD14 and PD15). The pins
 * stay unassigned.
 * PA11 = DM and PA12 = DP (DS13313 Table 7, FT_u pins 103/104); PA9 = VBUS
 * sense, PA10 = ID, PD10 = USB power-switch enable, PG7 = over-current alarm
 * (UM2407 Table 12). PA3 has OTG_HS_ULPI_D0 as AF10; the board has no ULPI
 * PHY and USB uses the full-speed port, so that does not conflict.
 */
#define OAMR_BOARD_RESERVED_PIN_TABLE(X) \
    X('A', 13, "SWDIO") \
    X('A', 14, "SWCLK") \
    X('A', 15, "JTDI") \
    X('B', 3, "SWO/JTDO") \
    X('B', 4, "NJTRST") \
    X('A', 9, "USB_OTG_FS_VBUS") \
    X('A', 10, "USB_OTG_FS_ID") \
    X('A', 11, "USB_OTG_FS_DM") \
    X('A', 12, "USB_OTG_FS_DP") \
    X('D', 10, "USB_FS_PWR_EN") \
    X('G', 7, "USB_FS_OVCR")

#endif /* OAMR_BOARD_PINS_H */

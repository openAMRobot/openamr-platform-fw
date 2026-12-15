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
 * OAMR_BOARD_OUTPUT_TABLE lists every discrete output the firmware drives
 * and the level at which it is inactive. The boot code applies it before any
 * peripheral starts. Pins are not driven at all between reset and that point
 * (STM32H7 GPIO reset state; RM0468), which external hardware has to cover.
 *
 * Connector and pin references: UM2407 Rev 6 Tables 18-21 (Zio CN7-CN10) and
 * Table 22 (morpho); alternate functions: DS13313 Rev 5 Table 8.
 */

/* X(port, pin, ioc_signal) */
#define OAMR_BOARD_IOC_PIN_TABLE(X) \
    X('A', 0, "UART4_TX") \
    X('A', 1, "ETH_REF_CLK") \
    X('A', 2, "ETH_MDIO") \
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
    X('G', 2, "GPIO_Output") \
    X('G', 3, "GPIO_Output") \
    X('G', 11, "ETH_TX_EN") \
    X('G', 13, "ETH_TXD0") \
    X('H', 0, "RCC_OSC_IN")

/*
 * X(name, port, pin, inactive_level, ioc_signal)
 *
 * MB7060 triggers: low between readings, pulse high at least 20 us to range
 * (pin map section 2.C; MB7060 datasheet). IMU chip select is active low.
 * LD2 (PE1, yellow LED) is on when the pin is high (UM2407 section 7.6.1);
 * PE1 is UART8_TX in the .ioc and is released to a GPIO output at start-up
 * by the runtime exception in main.c.
 */
#define OAMR_BOARD_OUTPUT_TABLE(X) \
    X("MB7060_TRIG_FRONT_LEFT", 'E', 2, 0, "GPIO_Output") \
    X("MB7060_TRIG_FRONT_RIGHT", 'E', 3, 0, "GPIO_Output") \
    X("MB7060_TRIG_REAR_LEFT", 'G', 2, 0, "GPIO_Output") \
    X("MB7060_TRIG_REAR_RIGHT", 'G', 3, 0, "GPIO_Output") \
    X("IMU_CS_N", 'E', 11, 1, "GPIO_Output") \
    X("LD2_DEBUG_LED", 'E', 1, 0, "UART8_TX")

#endif /* OAMR_BOARD_PINS_H */

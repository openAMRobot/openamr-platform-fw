/* SPDX-License-Identifier: MIT */
#ifndef BOARD_TRANSPORT_H
#define BOARD_TRANSPORT_H

#include "oamr/byte_transport.h"
#include "oamr/uart_rx.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The byte path to the host for micro-ROS (step 2.4 implements the client; step 2.1 only the byte path): a UART, on
 * the bench USART3 through the ST-LINK virtual COM port (PD8/PD9), on the robot a UART wired to the reComputer UART
 * header (OAMR_MICROROS_UART in oamr_board_config.h selects which; the robot USART is a proposal until the owner
 * approves it). Receive is the RXNE (RXFNE) interrupt into a ring buffer (firmware/transport/oamr/uart_rx.h); transmit
 * is polled and bounded. No DMA, no IDLE flag. The sensor UARTs (UART4, UART5, UART7, UART8, USART2, USART6) are
 * initialised and have no receive path.
 *
 * Everything above this file sees only the adapter below.
 */

/* Starts the receive interrupt of the selected UART. Call after the UART is initialised (MX_USART3_UART_Init). */
void board_transport_init(void);

/* The USART interrupt handler body (stm32h7xx_it.c calls it). */
void board_transport_uart_irq(void);

/* The adapter: read, write, available, dropped, errors. */
const oamr_byte_transport_t *board_transport_get(void);

/* The receiver state (counters and ring), for diagnostics and the Renode tests. */
const oamr_uart_rx_t *board_transport_rx(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_TRANSPORT_H */

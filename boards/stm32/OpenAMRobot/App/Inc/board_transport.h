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
 * the bench USART3 through the ST-LINK virtual COM port (PD8/PD9), on the robot UART9 (PD14/PD15) wired to the reComputer
 * UART header (OAMR_MICROROS_UART in oamr_board_config.h selects which). Receive is the RXNE (RXFNE) interrupt into a ring buffer (firmware/transport/oamr/uart_rx.h); transmit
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

/*
 * Interrupt-driven transmit for the micro-ROS session (step 2.4): bytes go into a ring (OAMR_UROS_TX_RING_BYTES) and the TXE interrupt moves them to the UART, so that
 * a message of a few hundred bytes never holds the main loop for its transmission time (26 ms for 300 bytes at 115200 baud). No DMA. tx_write copies what fits and
 * returns how many bytes it took (0 when the ring is full); the polled adapter write above is unchanged.
 */
uint32_t board_transport_tx_write(const uint8_t *src, uint32_t len);
/* Bytes sent by the transmit interrupt and bytes taken by tx_write that did not fit (counted as refused), since start; and bytes received. */
uint32_t board_transport_tx_bytes(void);
uint32_t board_transport_tx_refused(void);
uint32_t board_transport_rx_bytes(void);

/* The receiver state (counters and ring), for diagnostics and the Renode tests. */
const oamr_uart_rx_t *board_transport_rx(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_TRANSPORT_H */

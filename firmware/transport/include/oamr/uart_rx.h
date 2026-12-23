/* SPDX-License-Identifier: MIT */
#ifndef OAMR_UART_RX_H
#define OAMR_UART_RX_H

#include "oamr/byte_ring.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The decision logic of an interrupt-driven UART receiver, without any register access, so that it can be tested on
 * the host. The board port (boards/stm32/OpenAMRobot/App/Src/board_transport.c) calls oamr_uart_rx_isr() from the USART
 * interrupt handler with a copy of the status register and, when a byte is flagged, the byte read from the receive
 * data register; it writes the returned mask to the interrupt flag clear register. The receive path is the
 * RXNE (RXFNE) interrupt into a ring buffer: there is no DMA and no IDLE-flag detection anywhere.
 *
 * The bit positions below are those of USART_ISR and USART_ICR of the STM32H7 (RM0468 Rev 3, USART_ISR page 2131
 * to 2132, USART_ICR page 2138): PE bit 0, FE bit 1, NE bit 2, ORE bit 3, RXNE (RXFNE with the FIFO enabled) bit 5,
 * and the same positions for the clear flags PECF, FECF, NECF, ORECF. The board port checks them against the CMSIS
 * names at compile time.
 *
 * Policy (RM0468 section 53.5, "Overrun error", page 2070, and the flag descriptions):
 *  - A byte that arrives with a framing, noise or parity error flag is dropped, and the flag is counted: the
 *    stream above the UART (the micro-ROS serial framing has a CRC) never sees a byte the receiver doubted.
 *  - An overrun (ORE) is counted and cleared. With the FIFO disabled the byte in the receive data register is not
 *    lost (the byte that overran it is), so a byte flagged RXNE in the same status word is still stored.
 *  - A byte that finds the ring full is dropped and counted by the ring (oamr_byte_ring_overflow); unread data is
 *    never overwritten.
 *  - Every error flag that was set is cleared by the returned mask, so the interrupt does not stay pending.
 */
#define OAMR_UART_ISR_PE UINT32_C(0x01)
#define OAMR_UART_ISR_FE UINT32_C(0x02)
#define OAMR_UART_ISR_NE UINT32_C(0x04)
#define OAMR_UART_ISR_ORE UINT32_C(0x08)
#define OAMR_UART_ISR_RXNE UINT32_C(0x20)

#define OAMR_UART_ICR_PECF UINT32_C(0x01)
#define OAMR_UART_ICR_FECF UINT32_C(0x02)
#define OAMR_UART_ICR_NECF UINT32_C(0x04)
#define OAMR_UART_ICR_ORECF UINT32_C(0x08)

typedef struct {
    oamr_byte_ring_t ring;
    uint32_t received;  /* bytes stored in the ring */
    uint32_t overrun;   /* ORE flags seen */
    uint32_t framing;   /* FE flags seen (the byte is dropped) */
    uint32_t noise;     /* NE flags seen (the byte is dropped) */
    uint32_t parity;    /* PE flags seen (the byte is dropped; parity is off on the micro-ROS UART) */
} oamr_uart_rx_t;

/* Binds the receiver to its ring storage (a power-of-two size, see oamr_byte_ring_init) and zeroes the counters. */
bool oamr_uart_rx_init(oamr_uart_rx_t *rx, uint8_t *storage, uint32_t size);

/* Interrupt-handler body. isr is the status register; data is the byte read from the receive data register, used
 * only if isr has OAMR_UART_ISR_RXNE. Returns the value to write to the interrupt flag clear register. */
uint32_t oamr_uart_rx_isr(oamr_uart_rx_t *rx, uint32_t isr, uint8_t data);

/* Receive errors since init: overrun + framing + noise + parity. */
uint32_t oamr_uart_rx_errors(const oamr_uart_rx_t *rx);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_UART_RX_H */

/* SPDX-License-Identifier: MIT */
#include "oamr/uart_rx.h"

#include <stddef.h>

bool oamr_uart_rx_init(oamr_uart_rx_t *rx, uint8_t *storage, uint32_t size)
{
    if (rx == NULL) {
        return false;
    }
    rx->received = 0u;
    rx->overrun = 0u;
    rx->framing = 0u;
    rx->noise = 0u;
    rx->parity = 0u;
    return oamr_byte_ring_init(&rx->ring, storage, size);
}

uint32_t oamr_uart_rx_isr(oamr_uart_rx_t *rx, uint32_t isr, uint8_t data)
{
    uint32_t clear = 0u;
    bool doubtful = false;

    if ((isr & OAMR_UART_ISR_ORE) != 0u) {
        rx->overrun++;
        clear |= OAMR_UART_ICR_ORECF;
    }
    if ((isr & OAMR_UART_ISR_FE) != 0u) {
        rx->framing++;
        clear |= OAMR_UART_ICR_FECF;
        doubtful = true;
    }
    if ((isr & OAMR_UART_ISR_NE) != 0u) {
        rx->noise++;
        clear |= OAMR_UART_ICR_NECF;
        doubtful = true;
    }
    if ((isr & OAMR_UART_ISR_PE) != 0u) {
        rx->parity++;
        clear |= OAMR_UART_ICR_PECF;
        doubtful = true;
    }
    if ((isr & OAMR_UART_ISR_RXNE) != 0u && !doubtful) {
        if (oamr_byte_ring_put(&rx->ring, data)) {
            rx->received++;
        }
    }
    return clear;
}

uint32_t oamr_uart_rx_errors(const oamr_uart_rx_t *rx)
{
    return rx->overrun + rx->framing + rx->noise + rx->parity;
}

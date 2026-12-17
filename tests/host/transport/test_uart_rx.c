/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/uart_rx.h"

#include <stdint.h>

static uint8_t mem[8];

static void fresh(oamr_uart_rx_t *rx)
{
    CHECK(oamr_uart_rx_init(rx, mem, sizeof(mem)));
}

static void test_flag_positions_are_those_of_the_reference_manual(void)
{
    /* RM0468 Rev 3 USART_ISR and USART_ICR: PE 0, FE 1, NE 2, ORE 3, RXNE 5; the clear flags sit at the same places. */
    CHECK(OAMR_UART_ISR_PE == (1u << 0) && OAMR_UART_ISR_FE == (1u << 1) && OAMR_UART_ISR_NE == (1u << 2));
    CHECK(OAMR_UART_ISR_ORE == (1u << 3) && OAMR_UART_ISR_RXNE == (1u << 5));
    CHECK(OAMR_UART_ICR_PECF == OAMR_UART_ISR_PE && OAMR_UART_ICR_FECF == OAMR_UART_ISR_FE);
    CHECK(OAMR_UART_ICR_NECF == OAMR_UART_ISR_NE && OAMR_UART_ICR_ORECF == OAMR_UART_ISR_ORE);
}

static void test_init_rejects_a_bad_ring(void)
{
    oamr_uart_rx_t rx;

    CHECK(!oamr_uart_rx_init(NULL, mem, 8u));
    CHECK(!oamr_uart_rx_init(&rx, mem, 6u));
    CHECK(!oamr_uart_rx_init(&rx, NULL, 8u));
    CHECK(oamr_uart_rx_init(&rx, mem, 8u));
    CHECK(oamr_uart_rx_errors(&rx) == 0u && rx.received == 0u);
}

static void test_a_clean_byte_is_stored(void)
{
    oamr_uart_rx_t rx;
    uint8_t b = 0u;

    fresh(&rx);
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE, 0x5Au) == 0u);
    CHECK(rx.received == 1u && oamr_byte_ring_count(&rx.ring) == 1u);
    CHECK(oamr_byte_ring_get(&rx.ring, &b) && b == 0x5Au);
    CHECK(oamr_uart_rx_errors(&rx) == 0u);
}

static void test_no_flags_does_nothing_and_the_data_byte_is_ignored(void)
{
    oamr_uart_rx_t rx;

    fresh(&rx);
    CHECK(oamr_uart_rx_isr(&rx, 0u, 0xFFu) == 0u);
    CHECK(oamr_byte_ring_count(&rx.ring) == 0u && rx.received == 0u);
    /* flags that are not receive flags (TC, TXE) neither store nor clear anything */
    CHECK(oamr_uart_rx_isr(&rx, (1u << 6) | (1u << 7), 0xAAu) == 0u);
    CHECK(oamr_byte_ring_count(&rx.ring) == 0u);
}

static void test_framing_noise_and_parity_drop_the_byte_and_are_counted_and_cleared(void)
{
    oamr_uart_rx_t rx;

    fresh(&rx);
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE | OAMR_UART_ISR_FE, 0x11u) == OAMR_UART_ICR_FECF);
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE | OAMR_UART_ISR_NE, 0x22u) == OAMR_UART_ICR_NECF);
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE | OAMR_UART_ISR_PE, 0x33u) == OAMR_UART_ICR_PECF);
    CHECK(rx.framing == 1u && rx.noise == 1u && rx.parity == 1u && rx.overrun == 0u);
    CHECK(oamr_byte_ring_count(&rx.ring) == 0u && rx.received == 0u);
    CHECK(oamr_uart_rx_errors(&rx) == 3u);
    /* several at once: each counted, each cleared, the byte dropped */
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE | OAMR_UART_ISR_FE | OAMR_UART_ISR_NE, 0x44u) ==
          (OAMR_UART_ICR_FECF | OAMR_UART_ICR_NECF));
    CHECK(rx.framing == 2u && rx.noise == 2u && oamr_byte_ring_count(&rx.ring) == 0u);
    /* an error flag without RXNE is counted and cleared and stores nothing */
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_FE, 0x55u) == OAMR_UART_ICR_FECF);
    CHECK(rx.framing == 3u && oamr_byte_ring_count(&rx.ring) == 0u);
}

static void test_overrun_is_counted_and_cleared_and_the_held_byte_is_kept(void)
{
    oamr_uart_rx_t rx;
    uint8_t b = 0u;

    fresh(&rx);
    /* FIFO disabled: the byte already in RDR is not lost; the one that overran it is */
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE | OAMR_UART_ISR_ORE, 0x77u) == OAMR_UART_ICR_ORECF);
    CHECK(rx.overrun == 1u && rx.framing == 0u);
    CHECK(oamr_byte_ring_get(&rx.ring, &b) && b == 0x77u);
    /* ORE alone (the byte was read already) */
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_ORE, 0u) == OAMR_UART_ICR_ORECF);
    CHECK(rx.overrun == 2u && oamr_byte_ring_count(&rx.ring) == 0u);
    CHECK(oamr_uart_rx_errors(&rx) == 2u);
}

static void test_a_full_ring_drops_the_new_byte_and_counts_it_in_the_ring_only(void)
{
    oamr_uart_rx_t rx;
    uint32_t i;
    uint8_t b;

    fresh(&rx);
    for (i = 0u; i < 8u; i++) {
        CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE, (uint8_t)(0x10u + i)) == 0u);
    }
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE, 0xEEu) == 0u);
    CHECK(oamr_uart_rx_isr(&rx, OAMR_UART_ISR_RXNE, 0xEFu) == 0u);
    CHECK(rx.received == 8u);
    CHECK(oamr_byte_ring_overflow(&rx.ring) == 2u);
    CHECK(oamr_uart_rx_errors(&rx) == 0u); /* a full ring is not a UART error */
    for (i = 0u; i < 8u; i++) {
        CHECK(oamr_byte_ring_get(&rx.ring, &b) && b == (uint8_t)(0x10u + i)); /* nothing unread was overwritten */
    }
}

int main(void)
{
    RUN(test_flag_positions_are_those_of_the_reference_manual);
    RUN(test_init_rejects_a_bad_ring);
    RUN(test_a_clean_byte_is_stored);
    RUN(test_no_flags_does_nothing_and_the_data_byte_is_ignored);
    RUN(test_framing_noise_and_parity_drop_the_byte_and_are_counted_and_cleared);
    RUN(test_overrun_is_counted_and_cleared_and_the_held_byte_is_kept);
    RUN(test_a_full_ring_drops_the_new_byte_and_counts_it_in_the_ring_only);
    return TEST_END();
}

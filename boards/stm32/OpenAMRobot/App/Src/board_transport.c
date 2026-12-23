/* SPDX-License-Identifier: MIT */
#include "board_transport.h"

#include "main.h"
#include "oamr_base_config.h"
#include "oamr_board_config.h"

/* The UART behind the adapter, from OAMR_MICROROS_UART (oamr_board_config.h): USART3 on the bench (huart3 from
 * MX_USART3_UART_Init), UART9 on the robot (huart9 from MX_UART9_Init). The other one is initialised and has no receive
 * path in this image. */
#if OAMR_MICROROS_UART == OAMR_MICROROS_UART_BENCH
#define OAMR_TRANSPORT_USART USART3
#elif OAMR_MICROROS_UART == OAMR_MICROROS_UART_ROBOT
#define OAMR_TRANSPORT_USART UART9
#else
#error "no UART is wired for this OAMR_MICROROS_UART value"
#endif

/* The bit positions of oamr/uart_rx.h are those of the CMSIS register definitions. */
_Static_assert(OAMR_UART_ISR_PE == USART_ISR_PE && OAMR_UART_ISR_FE == USART_ISR_FE && OAMR_UART_ISR_NE == USART_ISR_NE &&
                   OAMR_UART_ISR_ORE == USART_ISR_ORE && OAMR_UART_ISR_RXNE == USART_ISR_RXNE_RXFNE,
               "the status flags of oamr/uart_rx.h are those of USART_ISR");
_Static_assert(OAMR_UART_ICR_PECF == USART_ICR_PECF && OAMR_UART_ICR_FECF == USART_ICR_FECF &&
                   OAMR_UART_ICR_NECF == USART_ICR_NECF && OAMR_UART_ICR_ORECF == USART_ICR_ORECF,
               "the clear flags of oamr/uart_rx.h are those of USART_ICR");

static uint8_t rx_storage[OAMR_TRANSPORT_RX_RING_BYTES];
static oamr_uart_rx_t uart_rx;

_Static_assert(OAMR_UROS_TX_RING_BYTES >= 2U && (OAMR_UROS_TX_RING_BYTES & (OAMR_UROS_TX_RING_BYTES - 1U)) == 0U, "the transmit ring is a power of two");
static uint8_t tx_storage[OAMR_UROS_TX_RING_BYTES];
static oamr_byte_ring_t tx_ring;
static volatile uint32_t tx_sent;
static uint32_t tx_refused;

static uint32_t transport_read(void *ctx, uint8_t *dst, uint32_t max)
{
  (void)ctx;
  return oamr_byte_ring_read(&uart_rx.ring, dst, max);
}

/* Polled transmit, bounded in time: a byte waits for TXE/TXFNF, and the whole call gives up after
 * OAMR_TRANSPORT_WRITE_TIMEOUT_MS (HAL ticks), far below the watchdog period. Returns the bytes sent. */
static uint32_t transport_write(void *ctx, const uint8_t *src, uint32_t len)
{
  const uint32_t start = HAL_GetTick();
  uint32_t sent = 0U;

  (void)ctx;
  if (src == NULL)
  {
    return 0U;
  }
  while (sent < len)
  {
    while ((OAMR_TRANSPORT_USART->ISR & USART_ISR_TXE_TXFNF) == 0U)
    {
      if ((HAL_GetTick() - start) > OAMR_TRANSPORT_WRITE_TIMEOUT_MS)
      {
        return sent;
      }
    }
    OAMR_TRANSPORT_USART->TDR = src[sent];
    sent++;
  }
  return sent;
}

static uint32_t transport_available(void *ctx)
{
  (void)ctx;
  return oamr_byte_ring_count(&uart_rx.ring);
}

static uint32_t transport_dropped(void *ctx)
{
  (void)ctx;
  return oamr_byte_ring_overflow(&uart_rx.ring);
}

static uint32_t transport_errors(void *ctx)
{
  (void)ctx;
  return oamr_uart_rx_errors(&uart_rx);
}

static const oamr_byte_transport_t adapter = {
    NULL, transport_read, transport_write, transport_available, transport_dropped, transport_errors,
};

/* The generated init (main.c) sets OAMR_MICROROS_UART_BAUD_DEFAULT. When the build asks for another rate (CMake cache
 * variable OAMR_MICROROS_UART_BAUD), the baud-rate register is written here with the HAL's own arithmetic (16 times
 * oversampling, no prescaler) from the kernel clock of the selected UART, with the UART disabled while it is written
 * (RM0468, USART_BRR: write it only when UE = 0). Nothing changes at the default rate. The kernel clock is the APB clock the
 * clock selection points at (USART3: APB1, the reset selection; UART9: APB2, set by its MSP); any other selection stops the
 * board (Error_Handler), as the rate would be wrong. */
#if OAMR_MICROROS_UART == OAMR_MICROROS_UART_BENCH
#define OAMR_TRANSPORT_KERNEL_HZ() \
  ((__HAL_RCC_GET_USART234578_SOURCE() == RCC_USART234578CLKSOURCE_D2PCLK1) ? HAL_RCC_GetPCLK1Freq() : 0U)
#else
#define OAMR_TRANSPORT_KERNEL_HZ() \
  ((__HAL_RCC_GET_USART16_SOURCE() == RCC_USART16CLKSOURCE_D2PCLK2) ? HAL_RCC_GetPCLK2Freq() : 0U)
#endif
static void board_transport_apply_baud(void)
{
#if OAMR_MICROROS_UART_BAUD_VALUE != OAMR_MICROROS_UART_BAUD_DEFAULT_VALUE
  const uint32_t kernel_hz = OAMR_TRANSPORT_KERNEL_HZ();
  const uint32_t brr = UART_DIV_SAMPLING16(kernel_hz, OAMR_MICROROS_UART_BAUD, UART_PRESCALER_DIV1);

  if (kernel_hz == 0U || brr < 16U || brr > 0xFFFFU)
  {
    Error_Handler();
  }
  CLEAR_BIT(OAMR_TRANSPORT_USART->CR1, USART_CR1_UE);
  WRITE_REG(OAMR_TRANSPORT_USART->BRR, brr);
  SET_BIT(OAMR_TRANSPORT_USART->CR1, USART_CR1_UE);
#endif
}

void board_transport_init(void)
{
  board_transport_apply_baud();
  if (!oamr_uart_rx_init(&uart_rx, rx_storage, (uint32_t)sizeof(rx_storage)))
  {
    /* The ring size is a power of two, checked by a static assert in oamr_board_config.h. */
    Error_Handler();
  }
  /* Drop whatever the receiver holds from before the interrupt was on, then enable the RXNE (RXFNE) interrupt
   * (USART_CR1.RXNEIE_RXFNEIE) and the error interrupt (USART_CR3.EIE), so that an overrun without a received byte
   * still reaches the handler. USART_ICR and USART_RQR are written, not read-modified. */
  if (!oamr_byte_ring_init(&tx_ring, tx_storage, (uint32_t)sizeof(tx_storage)))
  {
    Error_Handler();
  }
  OAMR_TRANSPORT_USART->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
  OAMR_TRANSPORT_USART->RQR = USART_RQR_RXFRQ;
  SET_BIT(OAMR_TRANSPORT_USART->CR3, USART_CR3_EIE);
  SET_BIT(OAMR_TRANSPORT_USART->CR1, USART_CR1_RXNEIE_RXFNEIE);
}

void board_transport_uart_irq(void)
{
  const uint32_t isr = OAMR_TRANSPORT_USART->ISR;
  uint8_t data = 0U;
  uint32_t clear;

  if ((isr & USART_ISR_RXNE_RXFNE) != 0U)
  {
    data = (uint8_t)OAMR_TRANSPORT_USART->RDR; /* reading RDR clears RXNE (RXFNE with the FIFO off: RXNE) */
  }
  clear = oamr_uart_rx_isr(&uart_rx, isr, data);
  if (clear != 0U)
  {
    OAMR_TRANSPORT_USART->ICR = clear;
  }
  if ((OAMR_TRANSPORT_USART->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0U && (isr & USART_ISR_TXE_TXFNF) != 0U)
  {
    uint8_t out;

    if (oamr_byte_ring_get(&tx_ring, &out))
    {
      OAMR_TRANSPORT_USART->TDR = out;
      tx_sent++;
    }
    else
    {
      CLEAR_BIT(OAMR_TRANSPORT_USART->CR1, USART_CR1_TXEIE_TXFNFIE); /* nothing left: the interrupt would fire for ever */
    }
  }
}

uint32_t board_transport_tx_write(const uint8_t *src, uint32_t len)
{
  uint32_t taken;

  if (src == NULL || len == 0U)
  {
    return 0U;
  }
  taken = oamr_byte_ring_write(&tx_ring, src, len);
  if (taken < len)
  {
    tx_refused += len - taken;
  }
  if (taken != 0U)
  {
    SET_BIT(OAMR_TRANSPORT_USART->CR1, USART_CR1_TXEIE_TXFNFIE);
  }
  return taken;
}

uint32_t board_transport_tx_bytes(void)
{
  return tx_sent;
}

uint32_t board_transport_tx_refused(void)
{
  return tx_refused;
}

uint32_t board_transport_rx_bytes(void)
{
  return uart_rx.received;
}

const oamr_byte_transport_t *board_transport_get(void)
{
  return &adapter;
}

const oamr_uart_rx_t *board_transport_rx(void)
{
  return &uart_rx;
}

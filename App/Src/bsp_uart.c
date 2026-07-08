/**
 ******************************************************************************
 * @file    bsp_uart.c
 * @brief   [L0/BSP] USART1 interrupt-driven RX *and* TX ring buffers.
 *
 *   RX IRQ decouples byte capture from the (slow) main loop so burst-sent
 *   commands are never dropped.
 *
 *   TX IRQ decouples printing from the main loop: BspUart_Write() enqueues
 *   and returns immediately (never busy-waits on the UART). The TXE interrupt
 *   drains the ring. If the ring is full the whole message is dropped and
 *   counted in g_uart_tx_drop.
 *
 *   NOTE: the 20 kHz FOC current loop runs in the ADC-injected ISR, so it is
 *   unaffected by main-loop timing regardless of UART activity.
 ******************************************************************************
 */
#include "bsp_uart.h"

/* huart1 is defined in main.c (CubeMX MX_USART1_UART_Init); USART1 base init
 * is owned by CubeMX. App owns the NVIC and the ring buffers. */

/* Ring sizes must be powers of two. */
#define RXBUF_SZ 256
#define TXBUF_SZ 1024

static volatile uint8_t  s_rx[RXBUF_SZ];
static volatile uint16_t s_rx_head = 0, s_rx_tail = 0;
static volatile uint8_t  s_tx[TXBUF_SZ];
static volatile uint16_t s_tx_head = 0, s_tx_tail = 0;

volatile uint32_t g_uart_tx_drop = 0;

void BspUart_Init(void)
{
  /* RX-not-empty interrupt, low priority (below motor/hall ISRs). */
  HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);
}

/* Direct-register ISR: push RX bytes into the ring (clear overrun), and
 * drain TX bytes from the ring while the data register is empty. */
void USART1_IRQHandler(void)
{
  uint32_t isr = huart1.Instance->ISR;

  if (isr & USART_ISR_ORE)
  {
    huart1.Instance->ICR = USART_ICR_ORECF;
  }

  if (isr & USART_ISR_RXNE)
  {
    uint8_t ch = (uint8_t)(huart1.Instance->RDR & 0xFFu);
    uint16_t nh = (uint16_t)((s_rx_head + 1u) & (RXBUF_SZ - 1u));
    if (nh != s_rx_tail)            /* drop if full (shouldn't happen) */
    {
      s_rx[s_rx_head] = ch;
      s_rx_head = nh;
    }
  }

  /* TXE: feed the next queued byte, or disable TXEIE when the ring empties. */
  if ((isr & USART_ISR_TXE) && (huart1.Instance->CR1 & USART_CR1_TXEIE))
  {
    if (s_tx_tail != s_tx_head)
    {
      huart1.Instance->TDR = s_tx[s_tx_tail];
      s_tx_tail = (uint16_t)((s_tx_tail + 1u) & (TXBUF_SZ - 1u));
    }
    if (s_tx_tail == s_tx_head)
    {
      __HAL_UART_DISABLE_IT(&huart1, UART_IT_TXE);
    }
  }
}

void BspUart_Write(const uint8_t *p, uint16_t n)
{
  /* free space (leave one slot from full to distinguish states) */
  uint16_t head = s_tx_head, tail = s_tx_tail;
  uint16_t used = (uint16_t)((head - tail) & (TXBUF_SZ - 1u));
  uint16_t freebytes = (uint16_t)(TXBUF_SZ - 1u - used);
  if (n > freebytes)
  {
    g_uart_tx_drop++;
    return;
  }
  for (uint16_t i = 0; i < n; i++)
  {
    s_tx[head] = p[i];
    head = (uint16_t)((head + 1u) & (TXBUF_SZ - 1u));
  }
  s_tx_head = head;
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_TXE);   /* kick the TXE ISR */
}

uint16_t BspUart_TxFree(void)
{
  uint16_t used = (uint16_t)((s_tx_head - s_tx_tail) & (TXBUF_SZ - 1u));
  return (uint16_t)(TXBUF_SZ - 1u - used);
}

int16_t BspUart_GetByte(void)
{
  if (s_rx_tail == s_rx_head) return -1;
  uint8_t ch = s_rx[s_rx_tail];
  s_rx_tail = (uint16_t)((s_rx_tail + 1u) & (RXBUF_SZ - 1u));
  return (int16_t)ch;
}

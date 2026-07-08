/**
 ******************************************************************************
 * @file    bsp_uart.h
 * @brief   [L0/BSP] USART1 (PA9/PA10, 115200 8N1) interrupt-driven RX/TX ring
 *          buffers. Pure non-blocking byte pipe - no line editing, no command
 *          parsing (that is app_cli, L2).
 ******************************************************************************
 */
#ifndef BSP_UART_H
#define BSP_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart1;

/* Count of messages dropped because the TX ring was full (telemetry is lossy
 * by design; we never block control for a print). */
extern volatile uint32_t g_uart_tx_drop;

void     BspUart_Init(void);      /* NVIC + RXNE interrupt enable          */
/* Enqueue a whole buffer; if it does not fit, drop it entirely (counted). */
void     BspUart_Write(const uint8_t *p, uint16_t n);
uint16_t BspUart_TxFree(void);    /* free bytes in the TX ring             */
int16_t  BspUart_GetByte(void);   /* next RX byte, or -1 if ring is empty  */

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
